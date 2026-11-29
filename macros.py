"""Tiered, self-extending skill library for the LLM driving the RoArm-M3 (wired into server.Dispatcher).

Levels (every tool's description starts with its tag; schemas also carry "level"):
  L0 primitive  move_to / move_joints / set_gripper / set_roll / wait / read_sensors (here, via roarm's CHECKED paths:
                check_target + IK + check_pose, move_xyz / move_joints, check_roll; never raw serial for the joints)
                + vision primitives look / detect / find_color (skills.py)
  L1 skill      skills.SKILLS (pick, place, locate, scan_table, ...) + motions.ACTIONS (motion_wave, motion_dance, ...)
  L2 task       saved, parameterised sequences (skill_library.json)
Library skills are sequences of strictly-lower-level tools with "{param}" / "{var.key[0]}" templates. They are
validated and dry-run in a mock sandbox before saving, start as "candidate", auto-promote to "trusted"
(3 successes and >= 80 % since the last status change), demote after 2 consecutive failures; trusted L1 -> L2 via
promote_skill. Every step goes back through Dispatcher.call (validation, operator gating, lock, safety, logging).
"""
import contextlib, copy, json, math, os, re, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
TAGS = {0: "[L0 primitive]", 1: "[L1 skill]", 2: "[L2 task]"}
META_TAG = "[meta]"
VISION_L0 = {"look", "detect", "find_color"}          # existing skills that count as L0 primitives
PROMOTE_N, PROMOTE_RATE, DEMOTE_CONSEC = 3, 0.8, 2
MAX_STEPS, HISTORY_CAP = 20, 100
NAME_RE = re.compile(r"[a-z][a-z0-9_]{2,39}")
IDENT_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]{0,39}")
TPL_RE = re.compile(r"\{([A-Za-z_][A-Za-z0-9_]*)((?:\.[A-Za-z0-9_]+|\[-?\d+\])*)\}")
ACCESS_RE = re.compile(r"\.([A-Za-z0-9_]+)|\[(-?\d+)\]")
PTYPES = {"string": str, "number": (int, float), "integer": int, "boolean": bool}
HEAVY = {"trace", "scene_now", "scene_ref", "compare", "scene_compare", "per_camera", "side_detections", "matches",
         "lift_evidence", "joints", "known", "parameters", "joint_range_rad"}


def library_path(mock):
    return os.environ.get("ROARM_SKILL_LIBRARY") or (
        os.path.join(HERE, "logs", "skill_library_mock.json") if mock else os.path.join(HERE, "skill_library.json"))


def base_level(name):
    """Level of a built-in tool (L0 prims + vision; everything else built in is L1)."""
    return 0 if name in PRIM_SCHEMAS or name in VISION_L0 else 1


# ------------------------------------------------------------------ L0 primitives
def _num(lo=None, hi=None, desc=""):
    d = {"type": "number", "description": desc}
    if lo is not None: d["minimum"] = lo
    if hi is not None: d["maximum"] = hi
    return d

def _obj(props, required=()):
    return {"type": "object", "properties": props, "required": list(required), "additionalProperties": False}

PRIM_SCHEMAS = {
    "move_to": ("Move the gripper tip to (x,y,z) mm in the arm frame (x forward, y left, z up; table z≈-117) with "
                "tool angle tilt_rad (≈1.57 horizontal, 3.14 pointing straight down; omit to keep the current one). "
                "Target + IK pose + gravity-sagged pose are safety-checked before anything moves.",
                _obj({"x": _num(desc="mm forward"), "y": _num(desc="mm left"), "z": _num(desc="mm up"),
                      "tilt_rad": _num(0.0, 3.3, "absolute tool angle a3 (rad)")}, ("x", "y", "z"))),
    "move_joints": ("Joint-space move to base b, shoulder s, elbow e, wrist t (rad). Every intermediate pose is "
                    "FK-checked; refused if outside verified joint ranges.",
                    _obj({k: _num(desc=d) for k, d in (("b", "base"), ("s", "shoulder"), ("e", "elbow"), ("t", "wrist pitch"))},
                         ("b", "s", "e", "t"))),
    "set_gripper": ("Open/close the jaws to a tip-to-tip width_mm (0 closed .. 90) or a raw joint value g "
                    "(3.13 closed .. 1.6 wide). Give exactly one. Does not detect contact (use gripper('close') for grasps).",
                    _obj({"width_mm": _num(0, 90, "tip-to-tip opening mm"), "g": _num(1.6, 3.13, "raw gripper joint rad")})),
    "set_roll": ("Rotate the wrist roll (jaw orientation) to rad; range-checked.",
                 _obj({"rad": _num(-2.6, 2.6, "wrist roll rad (0 = taught neutral)")}, ("rad",))),
    "wait": ("Pause s seconds (0-30) without moving, e.g. to let an object settle before looking.",
             _obj({"s": _num(0, 30, "seconds")}, ("s",))),
    "read_sensors": ("Raw sensor read: tip xyz, joints, tool angle, gripper, supply volts, per-joint loads, torque, "
                     "health verdict. No motion.", _obj({})),
}


class Primitives:
    """L0 motion tools. R = roarm module (real) or motions' I/O-free _DryRoarm (mock/sandbox: real safety math)."""

    def __init__(self, R, dry):
        import roarm, kin
        self.R, self.dry, self.roarm, self.kin = R, dry, roarm, kin
        self.fns = {n: self._safe(getattr(self, n)) for n in PRIM_SCHEMAS}

    def _safe(self, fn):
        def inner(**k):
            try:
                out = fn(**k); out.setdefault("ok", True)
                if self.dry: out["dry_run"] = True
                return out
            except self.roarm.SafetyError as e:
                return {"ok": False, "error": f"safety: {e}"}
            except Exception as e:
                return {"ok": False, "error": f"{type(e).__name__}: {e}"}
        inner.__name__, inner.__doc__ = fn.__name__, PRIM_SCHEMAS[fn.__name__][0]
        return inner

    def _healthy(self):
        if not self.dry: self.roarm.check_health(self.R.status())

    def _check_xyz(self, x, y, z, a3):
        self.roarm.check_target(x, y, z)
        try: q = self.kin.ik(x, y, z, a3)
        except ValueError as e: raise self.roarm.SafetyError(f"unreachable: {e}")
        self.roarm.check_pose(q)

    def _tip(self, st):
        return {"xyz": [round(st[k], 1) for k in "xyz"],
                "a3": round(self.kin.tool_angle(st["s"], st["e"], st["t"]), 3)}

    def move_to(self, x, y, z, tilt_rad=None):
        st = self.R.status()
        a3 = self.kin.tool_angle(st["s"], st["e"], st["t"]) if tilt_rad is None else float(tilt_rad)
        self._check_xyz(x, y, z, a3)                        # also checked inside roarm.move_xyz / move_joints
        c = self.R.move_xyz(x, y, z, a3=a3, verbose=False)
        return {"target": [x, y, z], **self._tip(c), "err_mm": c.get("_err_mm")}

    def move_joints(self, b, s, e, t):
        q = [b, s, e, t]
        self.roarm.check_pose(q)
        c = self.R.move_joints(q, verbose=False)
        return {"joints": [round(c[k], 4) for k in "bset"], **self._tip(c)}

    def set_gripper(self, width_mm=None, g=None):
        if (width_mm is None) == (g is None): raise ValueError("give exactly one of width_mm or g")
        g = self.roarm.g_for_width(width_mm) if g is None else g
        g = round(max(1.6, min(3.13, float(g))), 3)
        self._healthy()
        self.R.send({"T": 101, "joint": 6, "rad": g, "spd": 0, "acc": 10}, wait=0.8)
        if self.dry and hasattr(self.R, "_state"): self.R._state["g"] = g
        return {"g": g, "width_mm_est": round(_width(self.roarm.GRIP_TABLE, g))}

    def set_roll(self, rad):
        self.roarm.check_roll(rad); self._healthy()
        self.R.send({"T": 101, "joint": 5, "rad": round(float(rad), 4), "spd": 0, "acc": 10}, wait=1.0)
        return {"roll": round(float(rad), 4)}

    def wait(self, s):
        time.sleep(min(float(s), 0.05) if self.dry else float(s))
        return {"waited_s": float(s)}

    def read_sensors(self):
        st = self.R.status()
        out = {**self._tip(st), "joints": {k: round(st[k], 4) for k in "bsetrg" if k in st},
               "gripper_width_mm_est": round(_width(self.roarm.GRIP_TABLE, st.get("g", 3.13)))}
        if self.dry:
            out.update(volts=12.1, loads={k: 0 for k in "BSETRG"}, torque=True, health="ok (dry-run model)")
            return out
        out.update(volts=st["v"] / 100, loads={k: st["t" + k] for k in "BSETRG"},
                   torque=all(st.get("torswitch" + k) for k in "BSETR"))
        try: self.roarm.check_health(st); out["health"] = "ok"
        except self.roarm.SafetyError as e: out["health"] = f"UNHEALTHY: {e}"
        return out


def _width(table, g):
    for (g1, w1), (g2, w2) in zip(table, table[1:]):
        if g2 <= g <= g1: return w1 + (w2 - w1) * (g1 - g) / (g1 - g2)
    return 0.0 if g > table[0][0] else table[-1][1]


@contextlib.contextmanager
def dry_motions(motions, dryR):
    """Point motions.py at an I/O-free backend for one call (sandbox dry-run). Caller holds the dispatcher lock."""
    saved = (motions.R, motions.DRY_RUN)
    motions.R, motions.DRY_RUN = dryR, True
    try: yield
    finally: motions.R, motions.DRY_RUN = saved


# ------------------------------------------------------------------ templates
class TemplateError(ValueError):
    pass

def template_roots(obj):
    """All root variable names referenced by "{...}" templates anywhere in obj."""
    if isinstance(obj, str): return [m.group(1) for m in TPL_RE.finditer(obj)]
    if isinstance(obj, dict): return [r for v in obj.values() for r in template_roots(v)]
    if isinstance(obj, list): return [r for v in obj for r in template_roots(v)]
    return []

def _resolve(root, path, env):
    if root not in env: raise TemplateError(f"unknown variable '{root}'")
    v = env[root]
    for key, idx in ACCESS_RE.findall(path):
        try:
            if idx: v = v[int(idx)]
            elif isinstance(v, list) and key.lstrip("-").isdigit(): v = v[int(key)]
            else: v = v[key]
        except (KeyError, IndexError, TypeError):
            raise TemplateError(f"'{{{root}{path}}}' not found (no '{key or idx}' in {str(v)[:80]})")
    return v

def substitute(obj, env):
    """Fill templates. A string that is exactly one template keeps the value's type ("{loc.table_xy_mm[0]}" -> float)."""
    if isinstance(obj, str):
        m = TPL_RE.fullmatch(obj)
        if m: return _resolve(m.group(1), m.group(2), env)
        return TPL_RE.sub(lambda m: str(_resolve(m.group(1), m.group(2), env)), obj)
    if isinstance(obj, dict): return {k: substitute(v, env) for k, v in obj.items()}
    if isinstance(obj, list): return [substitute(v, env) for v in obj]
    return obj


# ------------------------------------------------------------------ persistence + records
SEEDS = {
    "move_object": {
        "description": "Move an object from a taught pick pose to a taught place pose: locate it (advisory), check the "
                       "scene (advisory), pick (must report holding), place, home.",
        "params": {"object": {"type": "string", "description": "object name for the detector", "default": "teal mints box"},
                   "pick_from": {"type": "string", "description": "taught pick pose name", "default": "pick_spot"},
                   "to": {"type": "string", "description": "taught place pose name", "default": "drop_spot"}},
        "steps": [{"tool": "locate", "args": {"object": "{object}"}, "save_as": "loc", "if_ok_false": "continue"},
                  {"tool": "check_scene", "args": {"name": "{pick_from}"}, "if_ok_false": "continue"},
                  {"tool": "pick", "args": {"name": "{pick_from}"}, "expect": {"holding": True}},
                  {"tool": "place", "args": {"name": "{to}"}},
                  {"tool": "home", "args": {}}]},
    "show_and_dance": {
        "description": "Present the gripper to the audience, dance a preset choreography, return home.",
        "params": {"preset": {"type": "string", "description": "dance preset name (see motion_dance)", "default": "happy"}},
        "steps": [{"tool": "motion_present", "args": {}}, {"tool": "motion_dance", "args": {"spec": "{preset}"}},
                  {"tool": "home", "args": {}}]},
    "inspect_table": {
        "description": "Survey the table: detect the listed objects (front+side cameras) then grab a picture.",
        "params": {"objects": {"type": "string", "description": "comma-separated object names",
                               "default": "teal box, cube, cup, pen, bottle, phone"},
                   "camera": {"type": "string", "description": "camera for the picture", "default": "front"}},
        "steps": [{"tool": "scan_table", "args": {"objects": "{objects}"}, "save_as": "scan"},
                  {"tool": "look", "args": {"camera": "{camera}"}}]},
}


def _now(): return time.strftime("%Y-%m-%dT%H:%M:%S")


def practice_quiet():
    return os.environ.get("ROARM_QUIET_PROMOTION") == "1"


class SkillLibrary:
    def __init__(self, path):
        self.path, self.lock = path, threading.RLock()
        self.skills = {}
        if os.path.exists(path):
            self.skills = json.load(open(path, encoding="utf-8")).get("skills", {})
        else:
            for n, s in SEEDS.items(): self.skills[n] = self._entry(n, s["description"], 2, s["params"], s["steps"], seed=True)
            self.save()

    @staticmethod
    def _entry(name, description, level, params, steps, seed=False):
        return {"name": name, "description": description, "level": level, "params": params, "steps": steps,
                "status": "candidate", "created": _now(), "seed": seed,
                "stats": {"runs": 0, "ok": 0, "fail": 0, "consec_fail": 0, "since_change": {"runs": 0, "ok": 0}},
                "history": [{"ts": _now(), "event": "seeded" if seed else "defined", "level": level}]}

    def save(self):
        with self.lock:
            os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"version": 1, "updated": _now(), "skills": self.skills}, f, indent=1, default=str)
            os.replace(tmp, self.path)                      # atomic

    def _log(self, s, **ev):
        s["history"].append({"ts": _now(), **ev}); del s["history"][:-HISTORY_CAP]

    def record(self, name, ok, practice=False, detail=None):
        """Book one real execution; apply promotion/demotion rules. Returns the status change (or None)."""
        with self.lock:
            s = self.skills[name]; st = s["stats"]; change = None
            st["runs"] += 1; st["since_change"]["runs"] += 1
            if ok:
                st["ok"] += 1; st["since_change"]["ok"] += 1; st["consec_fail"] = 0
            else:
                st["fail"] += 1; st["consec_fail"] += 1
            self._log(s, event="practice" if practice else "run", ok=bool(ok), detail=detail)
            sc = st["since_change"]
            if s["status"] == "candidate" and sc["ok"] >= PROMOTE_N and sc["ok"] / sc["runs"] >= PROMOTE_RATE:
                change = "trusted"
            elif s["status"] == "trusted" and st["consec_fail"] >= DEMOTE_CONSEC:
                change = "candidate"
            if change:
                self._log(s, event="auto-promoted" if change == "trusted" else "demoted", status=change,
                          reason=f"{sc['ok']}/{sc['runs']} ok" if change == "trusted" else f"{st['consec_fail']} consecutive failures")
                s["status"] = change; st["since_change"] = {"runs": 0, "ok": 0}; st["consec_fail"] = 0
            self.save()
            return change


def schema_of(s):
    props, req = {}, []
    for p, spec in s["params"].items():
        d = {"type": spec["type"], "description": spec.get("description", "")}
        if "default" in spec: d["default"] = spec["default"]
        else: req.append(p)
        props[p] = d
    return _obj(props, req)


def describe(s):
    st = s["stats"]
    rec = f"{st['ok']}/{st['runs']} ok" if st["runs"] else "never run"
    hint = " Prefer this over doing the steps by hand." if s["status"] == "trusted" else \
        " Candidate: still building its record; prefer trusted tools for important work, or practice it."
    flow = " -> ".join(x["tool"] for x in s["steps"])
    return f"{TAGS[s['level']]} {s['description']} [library {s['status']}, {rec}; steps: {flow}].{hint}"


# ------------------------------------------------------------------ meta tools
META_SCHEMAS = {
    "run_task": ("Do a known task the robust way: run the trusted L2 task first; if a step fails, DROP to its L1 skills "
                 "one by one (re-locating and retrying the failed one); if that fails too, hand back to you at L0 with "
                 "the failure details. Every level change is logged and counts toward promotion/demotion. "
                 "Use for tasks in the library such as move_cube.",
                 _obj({"task": {"type": "string", "description": "L2 task name, e.g. move_cube"},
                       "args": {"type": "object", "description": "the task's parameters, e.g. {cube: 'B', x: 220, y: 0}"}},
                      ["task"])),
    "list_skills": ("List tools by level (L0 primitive, L1 skill, L2 task) with library status, success stats and "
                    "params. Optional level filters to one level.",
                    _obj({"level": {"type": "integer", "minimum": 0, "maximum": 2, "description": "only this level"}})),
    "define_skill": (
        "Save a new parameterised skill composed of STRICTLY LOWER-level tools (level 1 may use only L0; level 2 may "
        "use L0+L1 incl. library L1 skills). Step args may use templates: '{param}' or results of earlier steps saved "
        "with save_as, e.g. '{loc.table_xy_mm[0]}'. Validated and dry-run in a mock sandbox before saving; starts as "
        "'candidate' and becomes 'trusted' after 3 successful runs (>=80%). No robot motion.",
        _obj({"name": {"type": "string", "description": "snake_case, 3-40 chars, new"},
              "description": {"type": "string", "description": "what it does / when to use it"},
              "level": {"type": "integer", "minimum": 1, "maximum": 2, "default": 2},
              "params": {"type": "object", "description": "{param: {type: string|number|integer|boolean, description, "
                                                          "default?}} (no default = required)", "default": {}},
              "steps": {"type": "array", "description": "ordered steps", "items": {
                  "type": "object", "required": ["tool"], "properties": {
                      "tool": {"type": "string"}, "args": {"type": "object"},
                      "save_as": {"type": "string", "description": "variable name for this step's result"},
                      "if_ok_false": {"type": "string", "enum": ["stop", "continue"], "description": "default stop"},
                      "expect": {"type": "object", "description": "result fields that must match, e.g. {holding: true}; "
                                                                  "mismatch counts as ok:false"}}}},
              "example_args": {"type": "object", "description": "values for required params, used for the dry-run",
                               "default": {}},
              "replace": {"type": "boolean", "default": False, "description": "overwrite an existing library skill "
                                                                               "(resets it to candidate)"}},
             ("name", "description", "steps"))),
    "promote_skill": ("Promote a TRUSTED level-1 library skill to level 2 (task). No motion.",
                      _obj({"name": {"type": "string"}}, ("name",))),
    "practice": ("Run a library skill in free time to build its success record (same execution path as calling it; "
                 "logged as practice). Moves the robot like a normal call.",
                 _obj({"name": {"type": "string"}, "args": {"type": "object", "default": {}}}, ("name",))),
}


class Macros:
    """Owns the library, L0 primitives and meta tools for one Dispatcher."""

    def __init__(self, disp, library=None, sandbox=False):
        self.d, self.sandbox = disp, sandbox
        mock = bool(getattr(disp.b, "mock", False))
        self.lib = library if library is not None else SkillLibrary(library_path(mock))
        self.dryR = None
        if sandbox or mock:
            if disp.motions is not None:
                self.dryR = disp.motions._DryRoarm() if sandbox else disp.motions.R
        if self.dryR is not None: self.prims = Primitives(self.dryR, True)
        elif sandbox or mock: self.prims = None          # no dry backend -> no L0 motion tools in mock
        else:
            import roarm; self.prims = Primitives(roarm, False)
        self._sandbox = None

    # ---- schemas
    def schemas(self, base_names):
        out = []
        if self.prims is not None:
            out += [{"name": n, "description": f"{TAGS[0]} {d}", "parameters": p, "operator": False, "level": 0}
                    for n, (d, p) in PRIM_SCHEMAS.items()]
        known = set(base_names) | {s["name"] for s in out}
        with self.lib.lock:
            for n, s in self.lib.skills.items():
                missing = [x["tool"] for x in s["steps"] if x["tool"] not in known and x["tool"] not in self.lib.skills]
                if missing: continue                      # tool not available in this server (e.g. dance missing)
                out.append({"name": n, "description": describe(s), "parameters": schema_of(s), "operator": False,
                            "level": s["level"], "library": {"status": s["status"], **s["stats"]}})
        if not self.sandbox:
            out += [{"name": n, "description": f"{META_TAG} {d}", "parameters": p, "operator": False, "level": None,
                     "meta": True} for n, (d, p) in META_SCHEMAS.items()]
        return out

    def level_of(self, name):
        if name in self.lib.skills: return self.lib.skills[name]["level"]
        if name in META_SCHEMAS: return None
        return base_level(name)

    def handles(self, name):
        return (self.prims is not None and name in PRIM_SCHEMAS) or name in self.lib.skills or \
               (not self.sandbox and name in META_SCHEMAS)

    def run(self, name, args, client):
        """Called by Dispatcher.call after argument validation."""
        if self.prims is not None and name in PRIM_SCHEMAS:
            with self.d.lock: return self.prims.fns[name](**args)
        if name in META_SCHEMAS and not self.sandbox:
            return getattr(self, "_meta_" + name)(args, client)
        return self.execute(name, args, client)

    # ---- execution
    def run_steps(self, steps, env, client):
        """Run steps through the dispatcher. Returns (ok, step_reports, final_result)."""
        reports, final, ok = [], None, True
        for i, step in enumerate(steps):
            try:
                args = substitute(step.get("args") or {}, env)
                res = self.d.call(step["tool"], args, client=client)
            except TemplateError as e:
                args, res = step.get("args") or {}, {"ok": False, "error": f"template: {e}"}
            good = bool(res.get("ok"))
            exp = step.get("expect") or {}
            bad = {k: res.get(k) for k, v in exp.items() if res.get(k) != v}
            if good and bad:
                good = False; res = {**res, "ok": False, "error": f"expectation failed: wanted {exp}, got {bad}"}
            if step.get("save_as"): env[step["save_as"]] = res
            reports.append({"step": i + 1, "tool": step["tool"], "args": args, "ok": good,
                            "result": {k: v for k, v in res.items() if k not in HEAVY}})
            final = res
            if not good:
                if step.get("if_ok_false") == "continue":
                    reports[-1]["continued"] = True; continue
                ok = False; break
        return ok, reports, final

    def execute(self, name, args, client, practice=False):
        s = self.lib.skills[name]
        env = {p: args.get(p, spec.get("default")) for p, spec in s["params"].items()}
        with self.d.lock:                                   # RLock: whole sequence is atomic w.r.t. other clients
            ok, reports, final = self.run_steps(s["steps"], env, f"{client}>{name}")
        out = {"ok": ok, "skill": name, "level": s["level"], "steps": reports,
               "final": {k: v for k, v in (final or {}).items() if k != "trace"}}
        if not ok:
            failed = reports[-1]
            out["error"] = f"step {failed['step']} ({failed['tool']}) failed: {failed['result'].get('error', 'ok=false')}"
        img = next((r["result"] for r in reversed(reports) if r["result"].get("path")), None)
        if img: out["path"] = img["path"]
        if self.sandbox:
            out["dry_run"] = True; return out
        change = self.lib.record(name, ok, practice, detail=None if ok else out["error"][:200])
        out["status"] = self.lib.skills[name]["status"]; out["stats"] = dict(self.lib.skills[name]["stats"])
        if change:
            out["status_change"] = change; out["tools_changed"] = True; self.d.refresh()
            if change == "trusted" and not practice_quiet():
                self._victory(name)
        return out

    def _victory(self, name):
        """A skill just earned 'trusted': announce it and do a short dance (the payoff of the learning loop)."""
        try:
            self.d.call("say", {"text": f"I have learned {name.replace('_', ' ')}! It is now a trusted skill.", "volume": 80},
                        client="victory")
            if "motion_dance" in self.d.params:
                self.d.call("motion_dance", {"spec": {"bpm": 120, "moves": [{"move": "sway", "beats": 4, "amp": 0.8},
                                                                          {"move": "bow", "beats": 4, "amp": 0.8}]}},
                            client="victory")
        except Exception:
            pass

    # ---- sandbox (mock skills + motions dry-run planners + dry L0) for define-time validation
    def get_sandbox(self):
        if self._sandbox is None:
            import server
            mb = server.MockSkills(); mb.delay = 0.0; mb.pick_fails = mb.cam_fails = 0
            self._sandbox = server.Dispatcher(mb, log_path=os.path.join(HERE, "logs", "skill_dryrun_calls.jsonl"),
                                              library=self.lib, sandbox=True)
        sb = self._sandbox
        try:                                                # same pose names as the real backend
            sb.b.POSES = {n: "" for n in self.d.b.list_poses().get("poses", {})} or sb.b.POSES
        except Exception:
            pass
        if getattr(self.d.b, "CAMERA_NAMES", None):         # same camera names as the real backend
            sb.b.CAMERA_NAMES = dict(self.d.b.CAMERA_NAMES)
        sb.b.at, sb.b.holding, sb.b.grip = "home", False, "closed"
        sb.refresh()
        return sb

    # ---- the ladder: start at the top, fall down a level on failure
    def _say(self, text):
        import os as _os
        if _os.environ.get("ROARM_NARRATE") == "1" and "say" in self.d.params:
            try: self.d.call("say", {"text": text}, client="ladder")
            except Exception: pass

    def _meta_run_task(self, args, client):
        name = args.get("task"); targs = args.get("args") or {}
        if name not in self.lib.skills:
            return {"ok": False, "error": f"unknown task '{name}'", "known": sorted(self.lib.skills)}
        s = self.lib.skills[name]
        ladder = []
        # level 3 (L2 task): one call
        self._say(f"I know this task. Running {name.replace('_', ' ')}.")
        top = self.execute(name, targs, f"{client}>ladder")
        ladder.append({"level": s["level"], "tool": name, "ok": top.get("ok"), "error": top.get("error")})
        if top.get("ok"):
            return {"ok": True, "task": name, "solved_at_level": s["level"], "ladder": ladder,
                    "status": top.get("status"), "stats": top.get("stats"), "status_change": top.get("status_change")}
        # level 2 (L1 skills): redo the remaining steps one by one, retrying the failed one after a fresh look
        failed_i = (top.get("steps") or [{}])[-1].get("step", 1) - 1
        self._say("That did not work. Dropping down a level to do it step by step.")
        env = {p: targs.get(p, spec.get("default")) for p, spec in s["params"].items()}
        steps = s["steps"][failed_i:]
        ok_l1, reports = True, []
        for k, step in enumerate(steps):
            for attempt in range(2):
                try:
                    a = substitute(step.get("args") or {}, env)
                except TemplateError as e:
                    a = step.get("args") or {}
                if attempt == 1 and "ask_help" in a:
                    a = {**a, "ask_help": True}                 # last L1 try: allowed to ask a person for help
                res = self.d.call(step["tool"], a, client=f"{client}>ladder-L1")
                exp = step.get("expect") or {}
                good = bool(res.get("ok")) and all(res.get(kk) == vv for kk, vv in exp.items())
                if step.get("save_as"): env[step["save_as"]] = res
                reports.append({"tool": step["tool"], "attempt": attempt + 1, "ok": good,
                                "error": None if good else res.get("error") or {kk: res.get(kk) for kk in exp}})
                if good or step.get("if_ok_false") == "continue":
                    break
                if attempt == 0:
                    self._say(f"{step['tool'].replace('_', ' ')} failed. Looking again and retrying.")
                    if "find_cubes" in self.d.params:
                        self.d.call("find_cubes", {}, client=f"{client}>ladder-L1")
            if not reports[-1]["ok"] and step.get("if_ok_false") != "continue":
                ok_l1 = False; break
        ladder.append({"level": s["level"] - 1, "steps": reports, "ok": ok_l1})
        if ok_l1:
            self._say("Recovered by going step by step.")
            self.lib._log(s, event="recovered_at_L1", task=name, failed_step=failed_i + 1)
            self.lib.save()
            return {"ok": True, "task": name, "solved_at_level": s["level"] - 1, "ladder": ladder,
                    "note": f"L2 task failed at step {failed_i + 1}; recovered with L1 skills. The L2 record counts the failure."}
        # level 1 (L0 primitives): hand back to the LLM
        self._say("I need to think about this one. Handing over to the planner.")
        self.lib._log(s, event="handoff_to_L0", task=name)
        self.lib.save()
        return {"ok": False, "task": name, "solved_at_level": None, "ladder": ladder, "handoff": "L0",
                "message": "Both the L2 task and its L1 skills failed. Compose a solution from L0 primitives "
                           "(move_to, set_gripper, set_roll, read_sensors, wait) using perception results, or ask_for_help. "
                           "If you succeed, define_skill the sequence so it can be promoted.",
                "primitives": [n for n in PRIM_SCHEMAS]}

    # ---- meta tools
    def _meta_list_skills(self, args, client):
        lvl = args.get("level")
        rows = []
        for t in self.d.schemas:
            if t.get("meta") or t.get("operator") or (lvl is not None and t.get("level") != lvl): continue
            row = {"name": t["name"], "level": t["level"], "params": list(t["parameters"]["properties"])}
            s = self.lib.skills.get(t["name"])
            if s:
                st = s["stats"]
                row.update(status=s["status"], runs=st["runs"], ok=st["ok"], fail=st["fail"],
                           success_rate=round(st["ok"] / st["runs"], 2) if st["runs"] else None,
                           steps=[x["tool"] for x in s["steps"]], param_specs=s["params"])
            rows.append(row)
        return {"ok": True, "skills": sorted(rows, key=lambda r: (-r["level"], r["name"])),
                "rules": f"prefer the highest level that fits; candidate->trusted after {PROMOTE_N} successes "
                         f"(>= {int(PROMOTE_RATE * 100)}%); demoted after {DEMOTE_CONSEC} consecutive failures"}

    def validate(self, name, description, level, params, steps, replace=False):
        """Static checks. Returns a list of reasons (empty = OK)."""
        errs = []
        builtin = {t["name"] for t in self.d.schemas if t["name"] not in self.lib.skills}
        if not isinstance(name, str) or not NAME_RE.fullmatch(name):
            errs.append("name must be 3-40 chars: lowercase letter then [a-z0-9_]")
        elif name in builtin or name.startswith("motion_"):
            errs.append(f"name '{name}' collides with a built-in tool")
        elif name in self.lib.skills and not replace:
            errs.append(f"'{name}' already exists (pass replace=true to overwrite, or pick a new name)")
        if not str(description or "").strip(): errs.append("description is required")
        if level not in (1, 2): errs.append("level must be 1 or 2")
        if not isinstance(params, dict): errs.append("params must be an object"); params = {}
        for p, spec in params.items():
            if not IDENT_RE.fullmatch(p): errs.append(f"param name '{p}' is not an identifier")
            if not isinstance(spec, dict) or spec.get("type") not in PTYPES:
                errs.append(f"param '{p}': type must be one of {list(PTYPES)}"); continue
            if "default" in spec:
                dv, t = spec["default"], PTYPES[spec["type"]]
                if not isinstance(dv, t) or (isinstance(dv, bool) and spec["type"] != "boolean"):
                    errs.append(f"param '{p}': default {dv!r} is not {spec['type']}")
        if not isinstance(steps, list) or not steps: return errs + ["steps must be a non-empty list"]
        if len(steps) > MAX_STEPS: errs.append(f"at most {MAX_STEPS} steps")
        known_vars = set(params)
        for i, st in enumerate(steps, 1):
            if not isinstance(st, dict) or not isinstance(st.get("tool"), str):
                errs.append(f"step {i}: needs a 'tool' string"); continue
            bad_keys = set(st) - {"tool", "args", "save_as", "if_ok_false", "expect"}
            if bad_keys: errs.append(f"step {i}: unknown keys {sorted(bad_keys)}")
            tool, a = st["tool"], st.get("args") or {}
            if not isinstance(a, dict): errs.append(f"step {i}: args must be an object"); a = {}
            if tool == name: errs.append(f"step {i}: a skill cannot call itself")
            elif tool in META_SCHEMAS: errs.append(f"step {i}: meta tool '{tool}' cannot be a step")
            elif tool not in self.d.params: errs.append(f"step {i}: unknown tool '{tool}'")
            elif self.d.ops.get(tool): errs.append(f"step {i}: '{tool}' is operator-only")
            elif isinstance(level, int) and not (self.level_of(tool) < level):
                errs.append(f"step {i}: '{tool}' is L{self.level_of(tool)}; a level-{level} skill may only use "
                            f"strictly lower levels")
            else:
                extra = set(a) - set(self.d.params[tool]["properties"])
                if extra: errs.append(f"step {i}: {tool} has no args {sorted(extra)}")
            for r in template_roots(a):
                if r not in known_vars:
                    errs.append(f"step {i}: template variable '{r}' is not a declared param or an earlier save_as")
            if st.get("if_ok_false", "stop") not in ("stop", "continue"):
                errs.append(f"step {i}: if_ok_false must be 'stop' or 'continue'")
            if "expect" in st and not isinstance(st["expect"], dict): errs.append(f"step {i}: expect must be an object")
            sv = st.get("save_as")
            if sv is not None:
                if not isinstance(sv, str) or not IDENT_RE.fullmatch(sv) or sv in params:
                    errs.append(f"step {i}: save_as must be a new identifier (not a param name)")
                else: known_vars.add(sv)
        return errs

    def dry_run(self, params, steps, example_args):
        """Run the sequence against the mock sandbox. Returns (ok, reports)."""
        missing = [p for p, s in params.items() if "default" not in s and p not in example_args]
        if missing: return False, [{"error": f"required params {missing} need a value in example_args for the dry-run"}]
        env = {p: example_args.get(p, s.get("default")) for p, s in params.items()}
        with self.d.lock:                                   # nothing real runs while motions point at the dry backend
            sb = self.get_sandbox()
            return sb.macros.run_steps(copy.deepcopy(steps), env, "dry-run")[:2]

    def _meta_define_skill(self, args, client):
        name, level = args.get("name"), args.get("level", 2)
        params, steps = args.get("params") or {}, args.get("steps")
        errs = self.validate(name, args.get("description"), level, params, steps, bool(args.get("replace")))
        if errs: return {"ok": False, "error": "refused: invalid skill", "reasons": errs}
        ok, reports = self.dry_run(params, steps, args.get("example_args") or {})
        if not ok:
            return {"ok": False, "error": "refused: dry-run in the mock sandbox failed", "dry_run": reports,
                    "reasons": [r.get("error") or f"step {r.get('step')} {r.get('tool')}: "
                                f"{r.get('result', {}).get('error')}" for r in reports if not r.get("ok")]}
        with self.lib.lock:
            old = self.lib.skills.get(name)
            e = SkillLibrary._entry(name, args["description"].strip(), level, params, steps)
            if old:
                e["history"] = old["history"] + [{"ts": _now(), "event": "replaced", "old_steps": old["steps"]}]
            self.lib.skills[name] = e; self.lib.save()
        self.d.refresh()
        return {"ok": True, "defined": name, "level": level, "status": "candidate", "tools_changed": True,
                "dry_run": [{"step": r["step"], "tool": r["tool"], "ok": r["ok"]} for r in reports],
                "note": f"call {name} (or practice) {PROMOTE_N}x successfully to make it trusted"}

    def _meta_promote_skill(self, args, client):
        name = args["name"]; s = self.lib.skills.get(name)
        if s is None: return {"ok": False, "error": f"no library skill '{name}'", "library": list(self.lib.skills)}
        if s["level"] != 1: return {"ok": False, "error": f"'{name}' is already L{s['level']} (only L1 -> L2)"}
        if s["status"] != "trusted":
            return {"ok": False, "error": f"'{name}' is {s['status']}: needs {PROMOTE_N} successful runs first",
                    "stats": s["stats"]}
        users = [n for n, o in self.lib.skills.items() if o["level"] == 2 and any(x["tool"] == name for x in o["steps"])]
        if users: return {"ok": False, "error": f"L2 skills {users} use '{name}' as a step; promoting would break them"}
        with self.lib.lock:
            s["level"] = 2; self.lib._log(s, event="promoted", level=2); self.lib.save()
        self.d.refresh()
        return {"ok": True, "promoted": name, "level": 2, "status": s["status"], "tools_changed": True}

    def _meta_practice(self, args, client):
        name = args["name"]
        if name not in self.lib.skills:
            return {"ok": False, "error": f"no library skill '{name}'", "library": list(self.lib.skills)}
        sargs = dict(args.get("args") or {})
        bad = self.d._validate(name, sargs)
        if bad: return bad
        out = self.execute(name, sargs, client, practice=True)
        out["practice"] = True
        return out
