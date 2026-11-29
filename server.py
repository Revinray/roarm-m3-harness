"""HTTP JSON bridge in front of skills.py: the "driver surface" an LLM harness talks to.

Run under Windows Python (needs COM port + webcams), or anywhere with --mock:
    python server.py [--mock] [--lan] [--port 8765]
Endpoints:
    GET  /skills             -> {"mock": bool, "skills": [{name, description, parameters (JSON schema), operator, level}]}
                                (also motion_<name> tools from motions.ACTIONS; in --mock they run motions' dry-run backend)
                                ?min_level=1 hides L0 primitives, ?max_level=1 hides L2 tasks, ?meta=0 hides meta tools
                                Levels/library: see macros.py and docs/skill_levels.md (L0 primitive, L1 skill, L2 task).
    POST /call               body {"skill": name, "args": {...}} -> skill result JSON (always has "ok")
    GET  /image?path=...     -> an image file under captures/ (results with a "path" also get "image_url")
All skill calls are serialised by one lock (single serial port). Every call is logged to logs/server_calls.jsonl.
ROARM_MOCK=1 is equivalent to --mock.
"""
import argparse, ast, contextlib, json, math, mimetypes, os, struct, sys, threading, time, zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, quote, urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import macros                         # tiered skill library + L0 primitives (inert until called)

HERE = os.path.dirname(os.path.abspath(__file__))
CAPTURES = os.path.join(HERE, "captures")
LOGS = os.path.join(HERE, "logs")
OPERATOR_ONLY = {"save_pose"}
CAMERA_POSE_SKILLS = {"point_at_camera", "adjust_camera_pose"}   # their `name` is a fixed camera, not a pose          # listed, but agents should not offer these to the model


# ------------------------------------------------------------------ schema generation
REQUIRED = object()

def _skill_signatures():
    """Parse skills.py with ast (its @_wrap decorator hides the real signatures from inspect).
    Returns {name: [(param, default_or_<required>), ...]} without importing/executing anything."""
    tree = ast.parse(open(os.path.join(HERE, "skills.py"), encoding="utf-8").read())
    sigs = {}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and not node.name.startswith("_"):
            args = node.args.args
            defs = [None] * (len(args) - len(node.args.defaults)) + node.args.defaults
            sigs[node.name] = [(a.arg, ast.literal_eval(d) if d is not None else REQUIRED) for a, d in zip(args, defs)]
    return sigs

PARAM_DESCS = {
    "name": "Predefined pose name returned by list_poses.",
    "desc": "Short human-readable description of the pose.",
    "action": "Gripper action: 'open' releases jaws, 'close' closes until stalled on an object.",
    "camera": "Camera to capture from: 'wrist' moves with the arm; 'side', 'back', 'front' are fixed table views.",
    "color": "Target color name for HSV color detection.",
    "min_area": "Minimum connected-component blob area in pixels (default 1500).",
}

def build_schemas(backend):
    """JSON-schema tool descriptions for every skill in backend.SKILLS."""
    sigs = _skill_signatures()
    poses = list(backend.list_poses().get("poses", {}))
    enums = {"camera": list(getattr(backend, "CAMERA_NAMES", {})), "color": list(getattr(backend, "COLORS", {})),
             "action": ["open", "close"]}
    out = []
    for name, fn in backend.SKILLS.items():
        props, required = {}, []
        for p, default in sigs.get(name, []):
            is_int = isinstance(default, int) and not isinstance(default, bool)
            sch = {"type": "integer" if is_int else "number" if isinstance(default, float) else "string"}
            if p in PARAM_DESCS: sch["description"] = PARAM_DESCS[p]
            if p in enums and enums[p]: sch["enum"] = enums[p]
            if p == "min_area": sch["minimum"] = 1
            if p == "name":
                if name in CAMERA_POSE_SKILLS:
                    sch["description"] = "Fixed camera name."
                    sch["enum"] = [c for c in enums["camera"] if c != "wrist"] or ["side", "back", "front"]
                elif name == "save_pose":
                    sch["description"] = "Pose name to save the arm's current position under."
                elif poses:
                    sch["enum"] = poses
                else:
                    sch["description"] = "Predefined pose name (none taught yet; call list_poses or ask an operator to teach poses)."
            if default is REQUIRED: required.append(p)
            else: sch["default"] = default
            props[p] = sch
        lvl = macros.base_level(name)
        out.append({"name": name, "description": macros.TAGS[lvl] + " " + " ".join((fn.__doc__ or "").split()), "level": lvl,
                    "parameters": {"type": "object", "properties": props, "required": required,
                                   "additionalProperties": False},
                    "operator": name in OPERATOR_ONLY})
    return out


# ------------------------------------------------------------------ smooth motions (motions.ACTIONS) as tools
MOTION_PREFIX = "motion_"

def load_motions(mock=False):
    """Import motions.py (inert until called). Mock -> its I/O-free dry-run backend (real safety math, no robot).
    Returns the module, or None if it cannot be imported (motion tools are then simply absent)."""
    try:
        sys.path.insert(0, HERE)
        import motions
    except Exception as e:
        sys.stderr.write(f"motion tools disabled: {type(e).__name__}: {e}\n"); return None
    if mock: motions.set_dry_run(True)
    return motions

HIDDEN_MOTIONS = {"nudge", "sweep"}   # pushes / low sweeps: operator-only (an LLM shouldn't shove props)
DRY_RUN_KW = {"dance"}                # motions with their own dry_run flag: forced True in mock/sandbox (else real serial!)


def motion_schemas(motions):
    if motions is None: return []
    return [{"name": MOTION_PREFIX + n, "operator": False, "parameters": sch, "level": 1,
             "description": f"{macros.TAGS[1]} {desc} {' '.join((fn.__doc__ or '').split())} Smooth Cartesian path, fully safety-checked "
                            "before any motion; coordinates are mm in the arm frame (x forward, y left)."}
            for n, (fn, sch, desc) in motions.ACTIONS.items() if n not in HIDDEN_MOTIONS]


# ------------------------------------------------------------------ mock backend
def _png(path, w=320, h=240, box=(110, 80, 100, 80)):
    """Write a placeholder PNG (grey table, teal box) with stdlib only."""
    bx, by, bw, bh = box
    rows = b"".join(b"\x00" + b"".join(bytes((40, 170, 160)) if bx <= x < bx + bw and by <= y < by + bh
                                       else bytes((128, 128, 128)) for x in range(w)) for y in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


# ---------------------------------------------------------------- narration (ROARM_NARRATE=1): the arm says what it does
NARRATE = os.environ.get("ROARM_NARRATE", "0") == "1"
_LINES = {
    "find_cubes": "Looking for the cubes.", "locate": "Looking for the {object}.", "detect": "Scanning the table.",
    "scan_table": "Scanning the table.", "pick_cube": "Picking up cube {cube}.", "place_cube": "Setting the cube down.",
    "pick": "Picking it up.", "place": "Putting it down.", "rest": "Going to rest.", "home": "Going home.",
    "light_up": "Shining my light on the {object}.", "listen": "Listening.", "motion_dance": "Let's dance!",
    "motion_wave": "Hello!", "greet_cameras": "Saying hello to the cameras.", "practice": "Practising {name}.",
    "define_skill": "Learning a new skill: {name}.", "promote_skill": "Promoting {name}.",
}


def narrate(skill, args):
    """Speak a short line for a skill call in the background (never blocks or fails the call)."""
    if not NARRATE or skill == "say":
        return
    t = _LINES.get(skill)
    if not t:
        return
    try:
        line = t.format(**{k: str(v) for k, v in args.items()}) if "{" in t else t
    except Exception:
        line = t.split("{")[0].strip()
    if skill == "place_cube" and args.get("on"):
        line = f"Stacking it on cube {args['on']}."
    elif skill == "place_cube" and "x" in args:
        line = f"Setting it down at {round(float(args['x']))}, {round(float(args['y']))}."
    import subprocess
    vol = os.environ.get("ROARM_SAY_VOLUME", "40")
    ps = ("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
          f"$s.Rate = 1; $s.Volume = {vol}; $s.Speak('{line.replace(chr(39), ' ')}')")
    meta = None
    try:                                  # also render to captures/audio_log/ for the video soundtrack (best-effort)
        import audiolog
        ps, meta = audiolog.speech_ps(line, vol, "narrate")
    except Exception:
        pass
    try:
        p = subprocess.Popen(["powershell.exe", "-NoProfile", "-Command", ps], stdout=subprocess.PIPE if meta else subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, text=True)
        if meta:
            def _fin():
                try:
                    out, _ = p.communicate(timeout=120)
                    audiolog.finish_speech(meta, out)
                except Exception:
                    pass
            threading.Thread(target=_fin, daemon=True).start()
    except Exception:
        pass


class MockSkills:
    """Plausible fake skills; never touches hardware. ROARM_MOCK_PICK_FAILS=N makes the first N picks miss."""
    CAMERA_NAMES = {"wrist": 1, "side": 2, "back": 3, "front": 4}
    COLORS = {c: None for c in ("teal", "red", "green", "blue", "yellow")}
    POSES = {"pick_spot": "table spot where test objects are put", "drop_spot": "drop area to the right",
             "above_table": "safe hover over the middle of the table", "camera_view": "wrist cam looks at table"}

    def __init__(self):
        self.at, self.holding, self.grip = "home", False, "closed"
        self.pick_fails = int(os.environ.get("ROARM_MOCK_PICK_FAILS", "0"))
        self.cam_fails = int(os.environ.get("ROARM_MOCK_CAM_FAILS", "0"))
        self.POSES = dict(MockSkills.POSES)
        self.mock, self.delay = True, 1.0       # delay=0 for the define_skill dry-run sandbox
        docs = _real_docs()           # docstrings come from skills.py so schemas match the real thing
        self.SKILLS = {}
        for n in ("cameras", "locate", "detect", "scan_table", "status", "home", "list_poses", "save_pose", "goto",
                  "gripper", "pick", "place", "look", "find_color", "check_scene",
                  "camera_poses", "point_at_camera", "adjust_camera_pose", "locate_cameras", "say",
                  "find_cubes", "pick_cube", "place_cube", "ask_for_help"):
            def f(*a, _b=getattr(self, n), **k):
                try: return _b(*a, **k)
                except Exception as e: return {"ok": False, "error": f"{type(e).__name__}: {e}"}
            f.__name__, f.__doc__ = n, docs.get(n, "")
            self.SKILLS[n] = f

    def status(self):
        return {"ok": True, "volts": 12.1, "xyz": [235.0, 0.0, 234.0], "joints": [0, 0, 1.57, 0, 0, 3.1],
                "a3": 0.0, "torque": True, "gripper": 3.1 if self.grip == "closed" else 2.0, "at": self.at, "mock": True}
    CUBES = {"A": [256.0, 60.0], "B": [126.0, 100.0], "C": [242.0, -199.0]}
    def find_cubes(self):
        return {"ok": True, "cubes": {k: {"xy_mm": v, "yaw_deg": 0.0} for k, v in self.CUBES.items() if k != self.holding},
                "visible": sorted(k for k in self.CUBES if k != self.holding), "mock": True}
    def ask_for_help(self, request="Could someone help me?", wait_s=20):
        return {"ok": True, "asked": request, "scene_changed": False, "changes": {}, "mock": True}
    def pick_cube(self, cube="A", ask_help=True):
        cube = str(cube).upper()
        if cube not in self.CUBES: return {"ok": False, "error": f"no cube {cube}"}
        if self.pick_fails > 0:                              # ROARM_MOCK_PICK_FAILS: rehearse the run_task fall-down ladder
            self.pick_fails -= 1; time.sleep(0.3 * self.delay)
            return {"ok": True, "cube": cube, "lifted": False, "holding": False, "still_on_table": True, "mock": True}
        time.sleep(0.5 * self.delay); self.holding = cube; self.grip = "closed"
        return {"ok": True, "cube": cube, "lifted": True, "holding": True, "grasp_xy": self.CUBES[cube], "mock": True}
    def place_cube(self, x=None, y=None, on=None):
        if not self.holding: return {"ok": False, "error": "not holding a cube"}
        xy = self.CUBES[str(on).upper()] if on else [float(x), float(y)]
        self.CUBES[self.holding] = list(xy); c, self.holding = self.holding, False
        return {"ok": True, "placed_at": xy, "stacked_on": on, "cube": c, "mock": True}
    def home(self):
        self.at, self.grip = "home", "closed"; time.sleep(0.2 * self.delay); return self.status()
    def list_poses(self):
        return {"ok": True, "poses": dict(self.POSES)}
    def save_pose(self, name, desc=""):
        self.POSES[name] = desc; return {"ok": True, "saved": name, "desc": desc, "mock": True}
    def goto(self, name):
        if name not in self.POSES: return {"ok": False, "error": f"unknown pose '{name}'", "known": list(self.POSES)}
        self.at = name; time.sleep(0.2 * self.delay); return {"ok": True, "at": name, "err_mm": 1.2}
    def gripper(self, action):
        if action not in ("open", "close"): return {"ok": False, "error": "action must be 'open' or 'close'"}
        self.grip = "open" if action == "open" else "closed"
        if action == "open": self.holding = False; return {"ok": True, "gripper": "open"}
        return {"ok": True, "gripper": "closed", "holding": self.holding, "g": 3.13, "width_mm_est": 0.0}
    def pick(self, name):
        if name not in self.POSES: return {"ok": False, "error": f"unknown pose '{name}'", "known": list(self.POSES)}
        self.at = name; time.sleep(0.3 * self.delay)
        if self.pick_fails > 0:
            self.pick_fails -= 1; self.holding = False
        else:
            self.holding = True
        self.grip = "closed"
        return {"ok": True, "picked_from": name, "holding": self.holding, "g": 2.71 if self.holding else 3.13}
    def place(self, name):
        if name not in self.POSES: return {"ok": False, "error": f"unknown pose '{name}'", "known": list(self.POSES)}
        self.at, self.holding = name, False; time.sleep(0.3 * self.delay); return {"ok": True, "placed_at": name}
    def look(self, camera="wrist"):
        if camera not in self.CAMERA_NAMES: return {"ok": False, "error": f"unknown camera '{camera}'"}
        if self.cam_fails > 0:
            self.cam_fails -= 1
            return {"ok": False, "error": f"camera {camera} gave no frame"}
        path = os.path.join(CAPTURES, "mock", f"{camera}_{time.strftime('%H%M%S')}.png"); _png(path)
        return {"ok": True, "camera": camera, "path": path, "mock": True}
    def find_color(self, color="teal", camera="wrist", min_area=1500):
        if color not in self.COLORS: return {"ok": False, "error": f"KeyError: '{color}'"}
        shot = self.look(camera)
        if not shot["ok"]: return shot
        if color != "teal" or self.holding:
            return {"ok": True, "visible": False, "camera": camera, "path": shot["path"]}
        return {"ok": True, "visible": True, "camera": camera, "center_px": [160, 120], "bbox": [110, 80, 100, 80],
                "area": 8000, "image_size": [320, 240], "path": shot["path"]}
    def cameras(self):
        return {"ok": True, "cameras": {k: f"mock {k} camera" for k in self.CAMERA_NAMES}}
    def locate(self, object="teal mints box", camera="auto"):
        shot = self.look("front")
        if not shot["ok"]: return shot
        if self.holding or "teal" not in object:
            return {"ok": True, "found": False, "object": object, "path": shot["path"]}
        return {"ok": True, "found": True, "object": object, "table_xy_mm": [232.0, 12.5], "radius_mm": 232.3,
                "cameras_used": ["front"], "spread_mm": 0.0, "score": 0.8, "path": shot["path"], "mock": True}
    def detect(self, objects="teal box, gripper, cube, cup, pen, laptop", camera="front", min_score=0.3):
        shot = self.look(camera)
        if not shot["ok"]: return shot
        names = [o.strip() for o in str(objects).split(",") if o.strip()]
        dets = [{"label": n, "score": 0.8, "bbox_px": [110, 80, 210, 160], "table_xy_mm": [232.0, 12.5]}
                for n in names if "teal" in n and not self.holding]
        return {"ok": True, "camera": camera, "detections": dets, "path": shot["path"], "mock": True}
    def scan_table(self, objects="teal box, cube, cup, pen, bottle, phone"):
        f = self.detect(objects, "front")
        if not f["ok"]: return f
        return {"ok": True, "objects": f["detections"], "path": f["path"], "side_detections": [], "mock": True}
    def check_scene(self, name):
        if name not in self.POSES: return {"ok": False, "error": f"unknown pose '{name}'"}
        return {"ok": True, "same": not self.holding, "mock": True}
    def say(self, text):
        return {"ok": True, "said": str(text)[:200], "mock": True}
    MOCK_CAMS3D = {"side": [300.0, -400.0, 100.0], "back": [-300.0, 0.0, 500.0], "front": [600.0, 300.0, 150.0]}
    def camera_poses(self):
        return {"ok": True, "cameras": {k: {"C_mm": v, "source": "auto"} for k, v in self.MOCK_CAMS3D.items()},
                "llm_adjusted": [], "mock": True}
    def point_at_camera(self, name):
        if name not in self.MOCK_CAMS3D: return {"ok": False, "error": f"no 3D estimate for camera '{name}'"}
        time.sleep(self.delay); self.at = f"pointing at {name}"
        path = os.path.join(CAPTURES, "mock", f"point_{name}_{time.strftime('%H%M%S')}.png"); _png(path)
        return {"ok": True, "camera": name, "detected": True, "angular_error_deg": 2.0, "path": path, "mock": True}
    def adjust_camera_pose(self, name, dx_mm=0.0, dy_mm=0.0, dz_mm=0.0):
        if name not in self.MOCK_CAMS3D: return {"ok": False, "error": f"no stored pose for '{name}'"}
        c = [a + float(b) for a, b in zip(self.MOCK_CAMS3D[name], (dx_mm, dy_mm, dz_mm))]
        return {"ok": True, "camera": name, "C_mm": c, "source": "llm_adjusted", "mock": True}
    def locate_cameras(self):
        time.sleep(self.delay); return {"ok": True, "cameras": self.camera_poses()["cameras"], "mock": True}


def load_backend(mock=False):
    """Return an object with .SKILLS {name: fn}, .list_poses(), .CAMERA_NAMES, .COLORS, .mock."""
    if mock:
        return MockSkills()
    sys.path.insert(0, HERE)
    import skills                     # importing is side-effect free (no serial I/O until a skill runs)
    skills.mock = False
    return skills


def _real_docs():
    tree = ast.parse(open(os.path.join(HERE, "skills.py"), encoding="utf-8").read())
    return {n.name: ast.get_docstring(n) or "" for n in tree.body if isinstance(n, ast.FunctionDef)}


# ------------------------------------------------------------------ dispatch (shared by HTTP server and agent local mode)
class Dispatcher:
    """One lock (an RLock: library sequences hold it across all their steps), schema validation, operator gating,
    logging. Tools: skills (L0 vision / L1), motion_* (L1), L0 primitives + library skills + meta tools (macros.py).
    sandbox=True: define_skill's dry-run copy (mock skills, motions' dry-run planners, dry L0, no recording)."""
    def __init__(self, backend, log_path=os.path.join(LOGS, "server_calls.jsonl"), library=None, sandbox=False):
        self.b, self.lock, self.log_path, self.sandbox = backend, threading.RLock(), log_path, sandbox
        self.dry = sandbox or bool(getattr(backend, "mock", False))
        self.motions = load_motions(bool(getattr(backend, "mock", False)) and not sandbox)
        self.schemas, self.ops, self.params = [], {}, {}
        self.macros = macros.Macros(self, library=library, sandbox=sandbox)
        self.refresh()
        os.makedirs(os.path.dirname(log_path), exist_ok=True)

    def refresh(self):
        """(Re)build tool schemas: skills (pose enum may have changed) + motion tools + L0 prims/library/meta."""
        base = build_schemas(self.b) + motion_schemas(self.motions)
        self.schemas = base + self.macros.schemas([t["name"] for t in base])
        self.ops = {t["name"]: bool(t.get("operator")) for t in self.schemas}
        self.params = {s["name"]: s["parameters"] for s in self.schemas}

    def tools(self, min_level=None, max_level=None, meta=True):
        """Schemas filtered by level (meta tools have level None and are kept unless meta=False)."""
        out = []
        for t in self.schemas:
            lv = t.get("level")
            if lv is None:
                if meta: out.append(t)
            elif (min_level is None or lv >= min_level) and (max_level is None or lv <= max_level):
                out.append(t)
        return out

    def _motion(self, skill):
        n = skill[len(MOTION_PREFIX):] if skill.startswith(MOTION_PREFIX) else None
        return self.motions.ACTIONS[n][0] if self.motions is not None and n in self.motions.ACTIONS else None

    def _run_motion(self, skill, mfn, args):
        if self.dry and skill[len(MOTION_PREFIX):] in DRY_RUN_KW:
            args = {**args, "dry_run": True}               # never let a mock/sandbox dance open the serial port
        ctx = macros.dry_motions(self.motions, self.macros.dryR) if self.sandbox else contextlib.nullcontext()
        with self.lock, ctx:
            try: return mfn(**args)
            except Exception as e: return {"ok": False, "error": f"{type(e).__name__}: {e}"}

    def call(self, skill, args=None, client=""):
        args = dict(args or {})
        t0 = time.time()
        if not self.dry and skill in self.params and not self.ops.get(skill):
            narrate(skill, args)
        mfn = self._motion(skill)
        if skill not in self.params:
            res = {"ok": False, "error": f"unknown skill '{skill}'", "known": list(self.params)}
        elif self.ops.get(skill):
            res = {"ok": False, "error": f"'{skill}' is operator-only (not callable over HTTP)"}
        else:
            res = self._validate(skill, args)
            if res is None:
                if mfn is not None:
                    res = self._run_motion(skill, mfn, args)
                    if isinstance(res, dict) and self.dry: res = {**res, "mock": True}
                elif self.macros.handles(skill):
                    try: res = self.macros.run(skill, args, client)
                    except Exception as e: res = {"ok": False, "error": f"{type(e).__name__}: {e}"}
                elif skill in self.b.SKILLS:
                    with self.lock:
                        try: res = self.b.SKILLS[skill](**args)
                        except Exception as e: res = {"ok": False, "error": f"{type(e).__name__}: {e}"}
                else:
                    res = {"ok": False, "error": f"no handler for '{skill}'"}
        res = dict(res) if isinstance(res, dict) else {"ok": False, "error": f"non-dict result {res!r}"}
        if res.get("path"):
            rel = _rel_capture(res["path"])
            if rel: res["image_url"] = "/image?path=" + quote(rel)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(json.dumps({"ts": time.strftime("%Y-%m-%dT%H:%M:%S"), "dur_s": round(time.time() - t0, 3),
                                "client": client, "mock": self.dry,
                                "skill": skill, "args": args, "result": res}, default=str) + "\n")
        return res

    def _validate(self, skill, args):
        sch = self.params[skill]; props = sch["properties"]
        extra = set(args) - set(props)
        if extra: return {"ok": False, "error": f"unexpected args {sorted(extra)} for {skill}", "parameters": sch}
        missing = [p for p in sch["required"] if p not in args]
        if missing: return {"ok": False, "error": f"missing args {missing} for {skill}", "parameters": sch}
        for k, v in list(args.items()):
            p = props[k]
            t = p.get("type")
            if t is None:
                continue                                   # anyOf / free-form (e.g. dance spec): callee validates
            if t == "boolean":
                if isinstance(v, str) and v.lower() in ("true", "false"): v = args[k] = v.lower() == "true"
                if not isinstance(v, bool): return {"ok": False, "error": f"arg {k} must be boolean"}
                continue
            if t in ("object", "array"):
                if not isinstance(v, dict if t == "object" else list): return {"ok": False, "error": f"arg {k} must be {t}"}
                continue
            if p["type"] in ("integer", "number"):
                kind = int if p["type"] == "integer" else float
                if isinstance(v, bool): return {"ok": False, "error": f"arg {k} must be {p['type']}"}
                try:
                    args[k] = kind(v)
                    if not math.isfinite(args[k]): raise ValueError
                except (TypeError, ValueError, OverflowError): return {"ok": False, "error": f"arg {k} must be {p['type']}"}
                if "minimum" in p and args[k] < p["minimum"]:
                    return {"ok": False, "error": f"arg {k} must be >= {p['minimum']}"}
                if "maximum" in p and args[k] > p["maximum"]:
                    return {"ok": False, "error": f"arg {k} must be <= {p['maximum']}"}
            else:
                args[k] = str(v)
            if "enum" in p and args[k] not in p["enum"]:
                if k == "name" and skill != "save_pose":
                    self.refresh()
                    p = self.params[skill]["properties"][k]
                    if "enum" not in p or args[k] in p["enum"]: continue
                return {"ok": False, "error": f"{k}={args[k]!r} not one of {p['enum']}"}
        return None


def _rel_capture(path):
    """Path relative to captures/ if `path` resolves inside it, else None (blocks traversal)."""
    if not path: return None
    full = os.path.realpath(path if os.path.isabs(path) else os.path.join(CAPTURES, path))
    root = os.path.realpath(CAPTURES)
    try:
        if os.path.commonpath([full, root]) != root: return None
    except ValueError:
        return None
    return os.path.relpath(full, root).replace(os.sep, "/")


# ------------------------------------------------------------------ HTTP
def make_handler(disp):
    class H(BaseHTTPRequestHandler):
        def _json(self, code, obj):
            body = json.dumps(obj, default=str).encode()
            self.send_response(code); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/skills":
                disp.refresh()                             # refresh pose enum if poses were taught
                q = parse_qs(u.query)
                try:
                    lim = {k: int(q[k][0]) for k in ("min_level", "max_level") if k in q}
                except ValueError:
                    return self._json(400, {"ok": False, "error": "min_level/max_level must be integers"})
                meta = q.get("meta", ["1"])[0] not in ("0", "false", "no")
                return self._json(200, {"mock": bool(getattr(disp.b, "mock", False)),
                                        "skills": disp.tools(meta=meta, **lim)})
            if u.path == "/image":
                rel = _rel_capture(parse_qs(u.query).get("path", [""])[0])
                full = rel and os.path.join(CAPTURES, rel)
                ctype = mimetypes.guess_type(full or "")[0] or ""
                if not full or not os.path.isfile(full) or not (ctype.startswith("image/") or ctype in ("audio/wav", "audio/x-wav")):
                    return self._json(404, {"ok": False, "error": "no such image under captures/"})
                data = open(full, "rb").read()
                self.send_response(200); self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
            if u.path in ("/", "/health"):
                return self._json(200, {"ok": True, "mock": bool(getattr(disp.b, "mock", False))})
            self._json(404, {"ok": False, "error": "GET /skills, POST /call, GET /image?path="})

        def do_POST(self):
            if urlparse(self.path).path != "/call":
                return self._json(404, {"ok": False, "error": "POST /call"})
            try:
                req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                skill, args = req["skill"], req.get("args") or {}
                if not isinstance(args, dict): raise ValueError("args must be an object")
            except Exception as e:
                return self._json(400, {"ok": False, "error": f"bad request: {e}"})
            self._json(200, disp.call(skill, args, client=self.client_address[0]))

        def log_message(self, fmt, *a):
            sys.stderr.write("%s %s\n" % (time.strftime("%H:%M:%S"), fmt % a))
    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mock", action="store_true", default=os.environ.get("ROARM_MOCK") == "1")
    ap.add_argument("--lan", action="store_true", help="bind 0.0.0.0 so other laptops can connect")
    ap.add_argument("--host", default=None); ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    host = a.host or ("0.0.0.0" if a.lan else "127.0.0.1")
    disp = Dispatcher(load_backend(a.mock))
    srv = ThreadingHTTPServer((host, a.port), make_handler(disp))
    print(f"roarm skill server on http://{host}:{a.port}  mock={a.mock}  skills={list(disp.params)}", flush=True)
    try: srv.serve_forever()
    except KeyboardInterrupt: pass


if __name__ == "__main__":
    main()
