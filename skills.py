"""RoArm-M3 skill layer — the ONLY interface an LLM/harness should use.

Every skill is safe to call in any order: it validates inputs, runs FK-checked motion from roarm.py,
returns a JSON-serialisable dict {"ok": bool, ...}, and never raises to the caller.
Positions are PREDEFINED (poses.json); the LLM chooses names, not coordinates.

Runs under Windows Python (COM port + webcams). CLI:  python skills.py <skill> [args...]
"""
import contextlib, functools, json, math, os, sys, time, traceback
import roarm as R
import kin

HERE = os.path.dirname(os.path.abspath(__file__))
POSES = os.path.join(HERE, "poses.json")
CAPS = os.path.join(HERE, "captures", "skills")
_FALLBACK_NAMES = {"wrist": 1, "side": 2, "back": 3, "front": 4}     # setup-2 hand mapping (fallback)
_FALLBACK_DESC = {
    "wrist": "on the gripper, looks along the tool; only useful when the gripper points at the table (e.g. camera_view pose)",
    "side": "low wide view: arm base at left, mat and props centre-right, laptops behind (overexposes light props; colour detection unreliable here)",
    "back": "behind/beside the arm looking up its column; sees props near the base in the foreground",
    "front": "oblique view of the mat with the arm base at the right; best overall view of props",
}


def _load_cameras():
    """cameras.json (written by `./bootstrap cameras`): {name: index, "_desc": {...}}; falls back to the setup-2 names."""
    try:
        c = json.load(open(os.path.join(HERE, "cameras.json")))
        names = {k: v for k, v in c.items() if not k.startswith("_") and isinstance(v, int)}
        if names:
            desc = {k: (c.get("_desc") or {}).get(k) or _FALLBACK_DESC.get(k) or f"camera index {v}" for k, v in names.items()}
            return names, desc
    except Exception:
        pass
    return dict(_FALLBACK_NAMES), dict(_FALLBACK_DESC)


CAMERA_NAMES, CAMERA_DESC = _load_cameras()      # USB index (may change across reboots: rerun ./bootstrap cameras)
HOME_JOINTS = [0.0, 0.0, 1.6, 0.0]   # firmware init pose (b,s,e,t)
APPROACH_MM = 85.0          # hover height above a pick/place point (was 60: tip only ~9 mm over the 75 mm box top, and the
                            # open-loop first pass lands ~12 mm low -> jaws pressed/turned/toppled the box, 2026-11-29)
GRIP_OPEN = 2.0             # ≈ 70 mm tip-to-tip
SQUEEZE_RAD = 0.35          # extra close past first contact (0.15 dropped the 32 mm cube at the venue: crocodile jaw wedges it out)

def _load():
    return json.load(open(POSES)) if os.path.exists(POSES) else {}

def _save(d):
    tmp = POSES + ".tmp"
    json.dump(d, open(tmp, "w"), indent=1)
    os.replace(tmp, POSES)                       # atomic: a crash can't truncate poses.json

def _safe_name(name):
    import re
    if not re.fullmatch(r"[A-Za-z0-9_\-]{1,40}", str(name)):
        raise ValueError(f"pose name '{name}' must be 1-40 chars of letters, digits, _ or -")
    return str(name)

def _wrap(fn):
    @functools.wraps(fn)
    def inner(*a, **k):
        try:
            out = fn(*a, **k); out.setdefault("ok", True); return out
        except R.SafetyError as e:
            msg = str(e); hint = None
            if "outside range" in msg or "unreachable" in msg:
                hint = "target out of reach: keep table targets 150–280 mm from the base axis (and higher for far points)"
            elif "radius" in msg:
                hint = "too close to the arm's base: move the target further out (>=150 mm)"
            elif "floor" in msg or "below" in msg:
                hint = "too low: raise the height/z"
            elif "from screen" in msg or "x=" in msg:
                hint = "too far forward / near an obstacle: bring the target closer"
            out = {"ok": False, "error": f"safety: {msg}"}
            if hint: out["hint"] = hint
            return out
        except Exception as e:
            return {"ok": False, "error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc(limit=2)}
    return inner


@contextlib.contextmanager
def _final_descent():
    """Grasp-mode margins + closed-loop xy/z correction, without the pessimistic sag pre-check
    (setup-2 finding: open-loop descents sag 10-13 mm low/outward and miss small objects)."""
    saved_sag = R.SAG_CHECK
    with R.grasp_mode():
        R.SAG_CHECK = False
        R.FLOOR_MARGIN_MM = 3.0     # closed-loop re-aims dip below a hand-taught low pose to cancel sag; tip ends at the taught z
        try:
            yield
        finally:
            R.SAG_CHECK = saved_sag

def _rise_if_low(min_clear=45.0):
    """If the tip is near the table (e.g. left at a taught grasp pose), first lift straight up by
    APPROACH_MM with closed-loop correction, so the path planner never starts below the floor margin."""
    st = R.status()
    if st["z"] < R.floor_z(st["x"], st["y"]) + min_clear:
        a3 = kin.tool_angle(st["s"], st["e"], st["t"])
        cands = [a3] + [c for c in (3.0, 2.9, 2.8, 2.6) if abs(c - a3) > 0.02]
        for i, c in enumerate(cands):      # a near-vertical tool rising 85 mm can exceed the wrist limit: tilt and retry
            try:
                with _final_descent():
                    R.move_xyz(st["x"], st["y"], st["z"] + APPROACH_MM, a3=c, verbose=False)
                break
            except R.SafetyError:
                if i == len(cands) - 1: raise

ROLL_CLEAR_MM = 20.0        # roll the wrist this far ABOVE the hover: rolling at hover (tip ~9 mm over a 75 mm box) swept the box 90 deg (2026-11-29)

def _hover_with_roll(p, x, y, z, a3):
    """Go to hover above (x,y,z): first to hover + ROLL_CLEAR_MM, set the taught roll there, then descend to hover."""
    for clear in (ROLL_CLEAR_MM, 10.0, 0.0):        # highest reachable roll height (wrist t <= 1.2 limits it at r ~ 260)
        try:
            R.move_xyz(x, y, z + APPROACH_MM + clear, a3=a3, verbose=False)
            break
        except R.SafetyError:
            continue
    _set_roll(p)
    try:
        R.move_xyz(x, y, z + APPROACH_MM, a3=a3, verbose=False)
    except R.SafetyError:
        # carrying the box the tip sags ~6 mm and the closed-loop re-aim above the hover can leave the elbow range
        # (drop_spot, e 1.241 < 1.25, 2026-11-29). A hover a few mm off is fine: accept it if close, else re-raise.
        st = R.status()
        if not (math.hypot(st["x"] - x, st["y"] - y) < 15 and abs(st["z"] - (z + APPROACH_MM)) < 20):
            raise

def _set_roll(p):
    """Restore the taught wrist roll (jaw orientation) of a pose."""
    r = p["joints"][4]; R.check_roll(r)
    R.send({"T": 101, "joint": 5, "rad": round(r, 4), "spd": 0, "acc": 10}, wait=1.0)

def _pose_of(st):
    return {"xyz": [round(st[k], 1) for k in "xyz"], "joints": [round(st[k], 4) for k in "bsetrg"],
            "a3": round(kin.tool_angle(st["s"], st["e"], st["t"]), 3)}

# ---------------------------------------------------------------- perception-free skills
@_wrap
def status():
    """Arm health and pose: voltage, tip xyz (mm), joints, torque, gripper opening."""
    st = R.status(); R.check_health(st)
    return {"volts": st["v"] / 100, **_pose_of(st), "torque": bool(st["torswitchB"]), "gripper": round(st["g"], 3)}

@_wrap
def home():
    """Move to the firmware home pose (arm up, forearm level, gripper closed)."""
    before = R.status()
    _rise_if_low()
    R.move_joints(HOME_JOINTS, verbose=False)       # checked move (firmware T:100 bypasses all checks)
    R.send({"T": 101, "joint": 5, "rad": 0.0, "spd": 0, "acc": 10}, wait=0.6)
    R.send({"T": 101, "joint": 6, "rad": 3.12, "spd": 0, "acc": 10}, wait=0.6)
    out = status()
    out["moved"] = bool(max(abs(before[k] - out["xyz"][i]) for i, k in enumerate("xyz")) > 5)
    return out

@_wrap
def list_poses():
    """Predefined poses: name -> {desc, xyz (mm, arm frame: x forward, y left, z up; table z≈-117), has_scene_ref}."""
    return {"poses": {k: {"desc": v.get("desc", ""), "xyz": v.get("xyz"), "has_scene_ref": "scene_ref" in v}
                      for k, v in _load().items() if not v.get("internal")},
            "notes": "pose xyz is the GRIPPER target; locate() reports the object's footprint centre - "
                     "they can differ by ~20-45 mm, that is normal. Trust lift_confirmed/holding over held_visual "
                     "(held_visual is an advisory wrist-cam check).",
            "workspace": "reachable tip radius from base axis ≈ 150–300 mm at table height; min 120 mm"}

@_wrap
def save_pose(name, desc=""):
    """Store the arm's CURRENT pose under `name` (operator/teaching use)."""
    name = _safe_name(name)
    d = _load(); d[name] = {**_pose_of(R.status()), "desc": desc, "saved": time.strftime("%F %T")}; _save(d)
    return {"saved": name, **d[name]}

@_wrap
def goto(name):
    """Move to a predefined pose by name (via a safe hover above it)."""
    p = _load().get(name)
    if p is None: return {"ok": False, "error": f"unknown pose '{name}'", "known": list(_load())}
    _rise_if_low()
    x, y, z = p["xyz"]
    _hover_with_roll(p, x, y, z, p["a3"])
    with _final_descent():
        c = R.move_xyz(x, y, z, a3=p["a3"], verbose=False)
    return {"at": name, "err_mm": c.get("_err_mm"), **_pose_of(c)}

@_wrap
def _open_to(g):
    R.send({"T": 101, "joint": 6, "rad": round(max(1.6, min(3.0, g)), 3), "spd": 0, "acc": 10}, wait=0.8)

@_wrap
def gripper(action):
    """'open' or 'close'. Close stops when the jaws stall on an object; reports whether something is held."""
    if action == "open":
        R.send({"T": 101, "joint": 6, "rad": GRIP_OPEN, "spd": 0, "acc": 10}, wait=0.8); return {"gripper": "open"}
    g = R.status()["g"]; held = False
    while g < 3.12:
        g = round(min(3.13, g + 0.06), 3); R.send({"T": 101, "joint": 6, "rad": g, "spd": 0, "acc": 10}, wait=0.4)
        st = R.status()
        if g - st["g"] > 0.08 or abs(st["tG"]) > 150:
            # contact: squeeze firmly (+SQUEEZE_RAD past contact) so the object can't slip out on the lift
            held = True; R.send({"T": 101, "joint": 6, "rad": round(min(3.13, st["g"] + SQUEEZE_RAD), 3), "spd": 0, "acc": 10}, wait=0.6); break
    st = R.status()
    return {"gripper": "closed", "holding": held, "g": round(st["g"], 3), "width_mm_est": _width(st["g"])}

def _width(g):
    t = R.GRIP_TABLE
    for (g1, w1), (g2, w2) in zip(t, t[1:]):
        if g2 <= g <= g1: return round(w1 + (w2 - w1) * (g1 - g) / (g1 - g2), 0)
    return 0.0

@_wrap
def pick(name):
    """Pick the object at predefined pose `name`: hover, open, descend, close until it holds, lift. Reports holding."""
    p = _load().get(name)
    if p is None: return {"ok": False, "error": f"unknown pose '{name}'"}
    _rise_if_low()
    x, y, z = p["xyz"]; a3 = p["a3"]
    _hover_with_roll(p, x, y, z, a3)
    # open only a little wider than the taught opening: the crocodile jaw sweeps out & down when opened wide
    pre = _scene_precheck(p, f"pick_{name}")                        # scene memory: is it where it was taught?
    if pre.get("abort"): return pre["abort"]
    _open_to(p["joints"][5] - 0.15)
    with _final_descent():
        R.move_xyz(x, y, z, a3=a3, verbose=False)
    g = gripper("close")
    with R.grasp_mode():
        R.move_xyz(x, y, z + APPROACH_MM, a3=a3, verbose=False)
    st = R.status()
    held_visual = None
    try:                                    # wrist cam looks along the jaws: a large teal blob right there = held
        fc = find_color("teal", "wrist", 20000)
        held_visual = bool(fc.get("visible"))
    except Exception:
        pass
    return {"held_visual": held_visual, "picked_from": name, "holding": g.get("holding") and st["g"] < 3.10, "g": round(st["g"], 3),
            **pre.get("info", {}), **_scene_after_pick(p, f"pick_{name}")}

@_wrap
def place(name):
    """Place the held object at predefined pose `name`: hover, descend, open, lift."""
    p = _load().get(name)
    if p is None: return {"ok": False, "error": f"unknown pose '{name}'"}
    _rise_if_low()
    x, y, z = p["xyz"]; a3 = p["a3"]
    _hover_with_roll(p, x, y, z, a3)
    with _final_descent():
        R.move_xyz(x, y, z, a3=a3, verbose=False)
    gripper("open")
    with R.grasp_mode():
        R.move_xyz(x, y, z + APPROACH_MM, a3=a3, verbose=False)
    R.send({"T": 101, "joint": 6, "rad": 3.1, "spd": 0, "acc": 10}, wait=0.6)
    return {"placed_at": name, **_scene_after_place(p, f"place_{name}")}

# ---------------------------------------------------------------- perception
@_wrap
def look(camera="wrist"):
    """Capture one image from a camera ('wrist','side','back','front'); returns the saved file path."""
    import cv2
    os.makedirs(CAPS, exist_ok=True)
    if camera not in CAMERA_NAMES: return {"ok": False, "error": f"unknown camera '{camera}'", "cameras": CAMERA_DESC}
    idx = CAMERA_NAMES[camera]
    ok, f = False, None
    import camgrab
    for attempt in range(2):                         # one retry on a dropped frame (camera hub if running)
        f = camgrab.grab(idx); ok = f is not None
        if ok: break
    if not ok: return {"ok": False, "error": f"camera {camera} gave no frame after retry"}
    auto_lit = False
    if float(f.mean()) < DARK_MEAN and _LED["level"] < 128:          # room dark: flash the arm's LED for this frame
        R.send({"T": 114, "led": 50 if camera == "wrist" else 255}, wait=0.4)   # wrist: 50 avoids blow-out up close
        f2 = camgrab.grab(idx, settle=0.5); ok2 = f2 is not None
        R.send({"T": 114, "led": _LED["level"]}, wait=0.2)
        if ok2: f, auto_lit = f2, True
    stamp = time.strftime('%H%M%S')
    path = os.path.join(CAPS, f"{camera}_{stamp}.jpg"); cv2.imwrite(path, f)
    posix = "/home/" + path.split("\\home\\", 1)[-1].replace("\\", "/") if "\\home\\" in path else path
    return {"camera": camera, "path": path, "posix_path": posix, "captured_at": time.strftime("%F %T"), "auto_lit": auto_lit,
            "camera_desc": CAMERA_DESC[camera]}

# teal: curtain sits at H~96-98; side cam overexposes the box (use front/wrist, or locate() with the GPU detector)
COLORS = {"teal": ((78, 90, 80), (94, 255, 255)), "red": ((0, 140, 90), (8, 255, 255)),
          "green": ((40, 90, 60), (78, 255, 255)), "blue": ((100, 150, 60), (125, 255, 255)),
          "yellow": ((20, 120, 120), (35, 255, 255))}

@_wrap
def find_color(color="teal", camera="wrist", min_area=1500):
    """Is an object of `color` visible in `camera`? Returns visibility, pixel centre, bbox and image path."""
    import cv2, numpy as np
    shot = look(camera)
    if not shot.get("ok"): return shot
    img = cv2.imread(shot["path"]); hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lo, hi = COLORS[color]; m = cv2.inRange(hsv, lo, hi)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    blobs = sorted((i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= int(min_area)),
                   key=lambda i: -st[i, cv2.CC_STAT_AREA])[:3]
    common = {"camera": camera, "path": shot["path"], "posix_path": shot["posix_path"],
              "captured_at": shot["captured_at"], "image_size": [img.shape[1], img.shape[0]]}
    if not blobs:
        return {"visible": False, **common, "note": "no blob above min_area; inspect the image before concluding"}
    found = [{"center_px": [round(float(cen[i][0])), round(float(cen[i][1]))], "bbox": [int(v) for v in st[i][:4]],
              "area": int(st[i, cv2.CC_STAT_AREA])} for i in blobs]
    return {"visible": True, **common, **found[0], "matches": found}

def teach_pose(name, desc=""):
    """OPERATOR ONLY (interactive terminal): torque off while the user holds the arm, user places the gripper
    exactly at the pose (e.g. jaws around the object at grasp height), presses Enter -> pose saved, torque back on
    at that pose (no jump). Not exposed to the LLM."""
    name = _safe_name(name)
    import threading
    print(f"TEACH POSE '{name}': HOLD THE FOREARM. Press Enter to release torque...")
    input()
    with R.open_serial() as s:
        s.write(b'{"T":210,"cmd":0}\n'); time.sleep(0.5)
        print("Move the gripper to the exact pose (jaws open around the object if this is a pick pose).")
        print("Keep holding it there and press Enter to save.")
        input()
        st = R._query(s, tries=5)
        st = R._query(s, tries=3) or st; R.hold_here(s, st); time.sleep(0.05); s.write(b'{"T":210,"cmd":1}\n'); time.sleep(0.5)
    d = _load(); d[name] = {**_pose_of(st), "desc": desc, "saved": time.strftime("%F %T"), "taught": "hand"}; _save(d)
    print(json.dumps({"saved": name, **d[name]}, indent=1)); print("Torque ON at that pose. You can let go.")
    print("Step back so your hand is out of view, then press Enter to record the scene (type s + Enter to skip).")
    if input().strip().lower() != "s":
        print(json.dumps(record_scene(name), indent=1))
    return {"saved": name}

# Cameras re-aimed away from the table (2026-11-29 01:40): their homographies and scene detections are stale -
# the side cam's "teal box" was the laptop screen (score 0.33-0.47 around the 0.40 threshold -> flaky check_scene/pick aborts).
OFF_TABLE_CAMS = {k for k, d in CAMERA_DESC.items() if "not for the table" in d}

def _homographies():
    """{camera name: (H_table_to_px, rms_mm)} for every calibrated camera present in CAMERA_NAMES."""
    import numpy as np
    try:
        hom = json.load(open(os.path.join(HERE, "logs", "homography.json")))
    except Exception:
        return {}
    out = {}
    for name, idx in CAMERA_NAMES.items():
        h = hom.get(str(idx))
        if h and name != "wrist" and name not in OFF_TABLE_CAMS:
            out[name] = (np.array(h["H_table_to_px"]), float(h.get("rms_mm") or 10.0))
    return out


def _locate_best():
    try:
        return json.load(open(os.path.join(HERE, "logs", "calib_method_best.json"))).get("locate") or {}
    except Exception:
        return {}


@_wrap
def locate(object="teal mints box", camera="auto"):
    """Where is an object on the table? GPU open-vocabulary detection in every calibrated fixed camera, projected
    through each camera's table-plane homography and fused (weighted by calibration error). Returns table x,y in mm
    (arm frame) of the object's footprint, per-camera estimates and image paths. Accuracy ≈ ±15 mm."""
    import urllib.request
    import numpy as np, cv2
    homs = _homographies()
    if not homs: return {"ok": False, "error": "no calibrated camera (run ./bootstrap cam_calib)"}
    best = _locate_best()
    mode = best.get("locate_mode", "fused")
    depth = 30.0 if best.get("depth_mode") == "depth30" else 0.0
    if camera not in ("auto", None, ""):
        if camera not in homs: return {"ok": False, "error": f"camera '{camera}' not calibrated", "calibrated": list(homs)}
        use = [camera]
    elif mode.startswith("single:") and mode[7:] in homs:
        use = [mode[7:]]
    else:
        use = list(homs)
    per, paths = {}, {}
    for cam in use:
        shot = look(cam)
        if not shot.get("ok"): continue
        paths[cam] = shot["posix_path"]
        req = urllib.request.Request("http://127.0.0.1:8770/detect", method="POST",
                                     data=json.dumps({"image_path": shot["posix_path"], "queries": [object]}).encode(),
                                     headers={"Content-Type": "application/json"})
        try:
            det = json.loads(urllib.request.urlopen(req, timeout=60).read())
        except Exception as e:
            return {"ok": False, "error": f"perception server unavailable ({e}); start perception/server.py in WSL"}
        ds = [d for d in det.get("detections", []) if d["score"] >= 0.4 and d.get("label", object) == object]
        if not ds: continue
        d = max(ds, key=lambda r: r["score"]); x0, y0, x1, y1 = d["bbox_xyxy"]
        H, rms = homs[cam]; Hi = np.linalg.inv(H)
        u, v = (x0 + x1) / 2, y1                               # bottom-centre = where it meets the table
        f = cv2.perspectiveTransform(np.array([[[u, v]]], float), Hi)[0, 0]
        if depth:                                              # shift half the depth away from the camera
            g = cv2.perspectiveTransform(np.array([[[u, v - 15]]], float), Hi)[0, 0]
            dirv = (g - f) / (np.linalg.norm(g - f) + 1e-9); f = f + 0.5 * depth * dirv
        per[cam] = {"xy": [round(float(f[0]), 1), round(float(f[1]), 1)], "score": round(d["score"], 3),
                    "bbox_px": [round(t) for t in d["bbox_xyxy"]], "w": d["score"] / max(rms, 3) ** 2}
    if not per:
        return {"ok": True, "found": False, "object": object, "paths": paths}
    W = np.array([p["w"] for p in per.values()]); XY = np.array([p["xy"] for p in per.values()])
    tx, ty = (XY * W[:, None]).sum(0) / W.sum()
    for p in per.values(): p.pop("w")
    first = next(iter(paths.values()))
    return {"ok": True, "found": True, "object": object, "table_xy_mm": [round(float(tx), 1), round(float(ty), 1)],
            "radius_mm": round(float(np.hypot(tx, ty)), 1), "per_camera": per, "cameras_used": list(per),
            "spread_mm": round(float(max(np.linalg.norm(XY - [tx, ty], axis=1))), 1),
            "score": max(p["score"] for p in per.values()), "path": first, "posix_path": first, "paths": paths}

def _perception(path, body, timeout=60):
    import urllib.request
    req = urllib.request.Request("http://127.0.0.1:8770" + path, method="POST", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=timeout).read())

def _table_xy(u, v):
    import numpy as np, cv2
    H = np.array(json.load(open(os.path.join(HERE, "logs", "homography.json")))["4"]["H_table_to_px"])
    tx, ty = cv2.perspectiveTransform(np.array([[[u, v]]], float), np.linalg.inv(H))[0, 0]
    return [round(float(tx), 1), round(float(ty), 1)]

@_wrap
def detect(objects="teal box, gripper, cube, cup, pen, laptop", camera="front", min_score=0.3):
    """Open-vocabulary vision (GPU Grounding DINO): find any named objects in a camera image.
    `objects` = comma-separated names. Returns each detection's label, score, pixel box and - for the
    calibrated front camera - its table x,y in mm (bottom-centre of the box). The image is attached so you can see it."""
    names = [o.strip() for o in str(objects).split(",") if o.strip()]
    shot = look(camera)
    if not shot.get("ok"): return shot
    try:
        det = _perception("/detect", {"image_path": shot["posix_path"], "queries": names})
    except Exception as e:
        return {"ok": False, "error": f"perception server unavailable ({e})", "path": shot["posix_path"]}
    out = []
    for d in det.get("detections", []):
        if d["score"] < float(min_score): continue
        x0, y0, x1, y1 = d["bbox_xyxy"]; item = {"label": d["label"], "score": round(d["score"], 3),
                                                  "bbox_px": [round(v) for v in d["bbox_xyxy"]]}
        if camera == "front":
            item["table_xy_mm"] = _table_xy((x0 + x1) / 2, y1)
        out.append(item)
    return {"camera": camera, "detections": out, "path": shot["posix_path"], "posix_path": shot["posix_path"]}

@_wrap
def scan_table(objects="teal box, cube, cup, pen, bottle, phone"):
    """What is on the table right now? Detects the named objects on the front and side cameras and returns a
    merged list with table x,y (front camera) so you can plan. Images attached."""
    f = detect(objects, "front"); s_ = detect(objects, "side")
    items = [d for d in f.get("detections", []) if d["label"] not in ("gripper",)]
    return {"objects": items, "front_path": f.get("posix_path"), "side_path": s_.get("posix_path"),
            "posix_path": f.get("posix_path"), "side_detections": s_.get("detections", []),
            "note": "table_xy_mm is from the front camera (±15 mm); side camera gives a second opinion"}

@_wrap
def listen(seconds=5):
    """Hear the room through the webcam microphone: records `seconds` (1-15) of audio and returns loudness,
    an estimated music tempo (BPM, with confidence) and the WAV path (the audio is attached so you can
    hear speech/commands). Use tempo_bpm to make motion_dance match the music."""
    import audio
    sec = max(1.0, min(15.0, float(seconds)))
    out = audio.listen(sec)
    out["posix_path"] = "/home/" + out["path"].split("\\home\\", 1)[-1].replace("\\", "/") if "\\home\\" in out["path"] else out["path"]
    return out

SAY_VOLUME = int(os.environ.get("ROARM_SAY_VOLUME", "40"))   # 0-100 speech volume (venue: soft); the JBL/system volume still applies

@_wrap
def say(text, volume=None):
    """Speak `text` out loud through the laptop speaker (Windows text-to-speech). Keep it short (<= 200 chars):
    narrate what you are doing or greet people. Optional volume 0-100 (default soft)."""
    import subprocess
    t = str(text).replace("'", " ")[:200]
    vol = SAY_VOLUME if volume is None else max(0, min(100, int(float(volume))))
    ps = ("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
          f"$s.Rate = 1; $s.Volume = {vol}; $s.Speak('{t}')")
    meta = None
    try:                                  # also render to captures/audio_log/ for the video soundtrack (best-effort)
        import audiolog
        ps, meta = audiolog.speech_ps(t, vol, "say")
    except Exception:
        pass
    r = subprocess.run(["powershell.exe", "-NoProfile", "-Command", ps], timeout=60, capture_output=True, text=True)
    try:
        if meta:
            audiolog.finish_speech(meta, r.stdout)
    except Exception:
        pass
    return {"said": t}

DARK_MEAN = 55          # mean grey level below which a frame counts as "dark" (room lights off)
_LED = {"level": 0}

@_wrap
def light(level=255):
    """Gripper LED: 0 = off ... 255 = full. It lights what the gripper / wrist camera faces.
    Turn it off when finished (the user rests in the dark)."""
    lv = max(0, min(255, int(level)))
    R.send({"T": 114, "led": lv}, wait=0.3); _LED["level"] = lv
    return {"led": lv}

@_wrap
def light_up(object="teal mints box"):
    """Night torch: point the gripper (and its LED) at an object found by locate(), light it for 3 s, then off."""
    loc = locate(object)
    if not loc.get("found"): return {"ok": False, "error": f"could not find {object}", "locate": loc}
    import motions
    x, y = loc["table_xy_mm"]
    light(120)
    try:
        for h in (110, 100):           # 100 keeps ~25 mm over a standing 75 mm box; 110 mm straight down at r ~250 needs wrist t 1.215 > 1.2 (2026-11-29) -> retry lower
            res = motions.ACTIONS["point_at"][0](x=x, y=y, height=h)
            if res.get("ok", True): break
        time.sleep(3.0)
    finally:
        light(0)
    pt = {k: res.get(k) for k in ("ok", "error") if k in res}; pt["height_mm"] = h
    out = {"lit": object, "table_xy_mm": [x, y], "point": pt}
    if res.get("ok") is False:          # was reported as success even when the arm could not point (2026-11-29)
        out.update(ok=False, error=f"found {object} but could not point at it: {res.get('error')}")
    return out

@_wrap
def rest():
    """Night rest: LED off, arm parked at home, nothing else moves or lights up until asked."""
    out = home()
    light(0)
    return {"resting": True, "led": 0, "home": {k: out.get(k) for k in ("ok", "xyz")}}

@_wrap
def cameras():
    """List camera names and what each one sees."""
    return {"cameras": CAMERA_DESC}

# ---------------------------------------------------------------- scene memory (scene.py + WSL GPU perception server)
# Every hook degrades gracefully: perception down / camera failure -> the check is skipped with a note, never raised.
# Disable all checks with env SCENE_CHECK=0.
SCENE_CAMS = tuple(k for k in CAMERA_NAMES if k != "wrist" and k not in OFF_TABLE_CAMS)
SCENE_OBJECTS = ["teal mints box"]

def _scene_safe(fallback_key):
    """Decorator: a scene hook that fails returns {fallback_key: None, "scene_note": error} instead of raising."""
    def deco(fn):
        @functools.wraps(fn)
        def inner(*a, **k):
            try:
                return fn(*a, **k)
            except Exception as e:
                return {fallback_key: None, "scene_note": f"scene hook failed ({type(e).__name__}: {e})"}
        return inner
    return deco

def _scene_now(objects=None, name=None):
    """Fresh scene snapshot from side/back/front. Returns (scene, None) or (None, note)."""
    if os.environ.get("SCENE_CHECK", "1") == "0": return None, "scene checks disabled (SCENE_CHECK=0)"
    try:
        import scene
        if not scene.available(): return None, "perception server down (start perception/server.py in WSL): scene check skipped"
        paths = {}
        for cam in SCENE_CAMS:
            shot = look(cam)
            if shot.get("ok"):
                paths[cam] = shot["posix_path"] if shot["posix_path"].startswith("/") else shot["path"]
        if not paths: return None, "no camera frames: scene check skipped"
        stamp = time.strftime("%H%M%S")
        return scene.snapshot(paths, objects or SCENE_OBJECTS, name=f"{name}_{stamp}" if name else None), None
    except Exception as e:
        return None, f"scene check skipped ({type(e).__name__}: {e})"

def _scene_precheck(p, tag):
    """Before descending: compare a fresh snapshot with the pose's scene_ref. {"abort": result} if it differs."""
    if not p.get("scene_ref"): return {}
    try:
        return _scene_precheck_inner(p, tag)
    except Exception as e:
        return {"info": {"scene_check": f"scene check skipped ({type(e).__name__}: {e})"}}

def _scene_precheck_inner(p, tag):
    now, note = _scene_now(p["scene_ref"].get("objects"), f"{tag}_pre")
    if now is None: return {"info": {"scene_check": note}}
    import scene
    cmp = scene.compare(p["scene_ref"], now)
    occluded = _occluded_only(cmp)
    if not cmp["same"] and not occluded:
        return {"abort": {"ok": False, "error": "object not where it was taught", "compare": cmp,
                          "scene_now": scene.summary(now), "scene_ref": scene.summary(p["scene_ref"])}}
    note = "matches taught scene" + (f" (arm hides it from {', '.join(occluded)} at hover; other cameras agree)" if occluded else "")
    return {"info": {"scene_check": note, "scene_compare": cmp}}

def _occluded_only(cmp):
    """At hover the arm can hide the object from a camera (back cam score 0.39 < 0.40 with the 85 mm hover, 2026-11-29).
    If every per-camera failure is 'missing' and at least one camera still sees it unchanged -> list of hidden cams, else []."""
    hidden, ok = [], 0
    for cams in cmp.get("per_object", {}).values():
        for cam, r in cams.items():
            st = r.get("status")
            if st == "ok": ok += 1
            elif st == "missing": hidden.append(cam)
            elif st != "not_checked": return []
    return hidden if hidden and ok else []

@_scene_safe("lift_confirmed")
def _scene_after_pick(p, tag):
    """After the lift: did the object leave its taught spot (moved / gone / rose)?"""
    if not p.get("scene_ref"): return {}
    now, note = _scene_now(p["scene_ref"].get("objects"), f"{tag}_post")
    if now is None: return {"lift_confirmed": None, "lift_note": note}
    import scene
    m = scene.object_moved_or_lifted(p["scene_ref"], now)
    return {"lift_confirmed": m.get("lifted", m["moved"]), "pushed": m.get("pushed"), "lift_evidence": m}

@_scene_safe("place_confirmed")
def _scene_after_place(p, tag):
    """After releasing: is the object on the table near the drop point (cam-4 homography), or matching the drop
    pose's scene_ref if that was taught with the object in place?"""
    objs = (p.get("scene_ref") or {}).get("objects") or SCENE_OBJECTS
    now, note = _scene_now(objs, tag)
    if now is None: return {"place_confirmed": None, "place_note": note}
    import scene
    out = {"scene_now": scene.summary(now)}
    near = scene.object_near(now, p["xyz"][:2], obj=objs[0], radius_mm=90.0)
    if near is not None: out["place_near"] = near
    ref = p.get("scene_ref")
    if ref and any(r.get("visible") for r in ref["per_object"].get(objs[0], {}).values()):
        out["place_compare"] = scene.compare(ref, now, tol_px=45, tol_deg=30)
    if "place_compare" in out and near is None:
        out["place_confirmed"] = out["place_compare"]["same"]
    elif near is not None:
        bad = [r for r in out.get("place_compare", {}).get("reasons", []) if "shape" in r or "missing" in r]
        out["place_confirmed"] = bool(near["near"]) and not bad
        if bad: out["place_note"] = "object near the drop point but its shape changed (tipped?): " + "; ".join(bad)
    else:
        seen = any(r.get("visible") for r in now["per_object"].get(objs[0], {}).values())
        out["place_confirmed"] = None; out["place_note"] = f"no drop reference; object visible={seen}"
    tipped = _tipped_vs_any_ref(now, objs[0], skip=ref)
    if tipped:   # no drop scene_ref: a box that fell flat 56 mm from drop_spot was 'confirmed' (2026-11-29)
        out["place_confirmed"] = False; out["tipped"] = tipped
        out["place_note"] = (out.get("place_note", "") + "; " if out.get("place_note") else "") + "object lies differently than when it was taught standing (tipped?)"
    return out

def _tipped_vs_any_ref(now, obj, skip=None, max_dang=45.0):
    """Compare the object's mask long-axis angle per camera with how it looked in any taught scene_ref (e.g. standing
    at pick_spot). A >45 deg change of an elongated mask = it fell over / lies flat. Returns evidence list or []."""
    import scene
    ev = []
    for name, q in _load().items():
        ref = q.get("scene_ref")
        if not ref or ref is skip or q.get("internal"): continue      # internal temp poses (box_auto: box lying flat)
        for cam, r in ref.get("per_object", {}).get(obj, {}).items():
            n = now.get("per_object", {}).get(obj, {}).get(cam)
            if cam in OFF_TABLE_CAMS or not (r.get("visible") and n and n.get("visible")): continue
            if min(r.get("aspect") or 1, n.get("aspect") or 1) < 1.6: continue
            d = scene._angle_diff(r["angle_deg"], n["angle_deg"])
            if d > max_dang: ev.append(f"{cam}: long axis {r['angle_deg']:.0f} -> {n['angle_deg']:.0f} deg vs '{name}' ref")
        if ev: break
    return ev

def record_scene(name):
    """OPERATOR: store the CURRENT scene (object placed exactly as for pose `name`) as that pose's scene_ref."""
    name = _safe_name(name)
    d = _load()
    if name not in d: return {"ok": False, "error": f"unknown pose '{name}'"}
    sc, note = _scene_now(SCENE_OBJECTS, f"ref_{name}")
    if sc is None: return {"ok": False, "error": note}
    d = _load(); d[name]["scene_ref"] = sc; _save(d)
    import scene
    return {"ok": True, "pose": name, "scene_ref": scene.summary(sc), "saved": sc.get("saved")}

@_wrap
def check_scene(name):
    """Does the scene still match how pose `name` was taught (object position/orientation)? No motion."""
    p = _load().get(name)
    if p is None: return {"ok": False, "error": f"unknown pose '{name}'"}
    if not p.get("scene_ref"): return {"ok": False, "error": f"pose '{name}' has no scene_ref (teach_pose or record_scene)"}
    now, note = _scene_now(p["scene_ref"].get("objects"), f"check_{name}")
    if now is None: return {"ok": False, "error": note}
    import scene
    cmp = scene.compare(p["scene_ref"], now)
    return {"same": cmp["same"], "compare": cmp,
            "scene_now": scene.summary(now), "scene_ref": scene.summary(p["scene_ref"])}

# ---------------------------------------------------------------- camera localisation (camera_locate.py)
@_wrap
def camera_poses():
    """Where each fixed camera is in the arm frame (mm, x forward, y left, z up): centre C_mm, optical axis,
    reprojection rms, number of calibration points, source ('auto' or 'llm_adjusted'), and the last
    point_at_camera check (angular error of the wrist-cam detection). No motion."""
    import camera_locate as L
    d = L._j(L.OUT, {}) or {}
    cams = {k: v for k, v in d.items() if not k.startswith("_")}
    return {"cameras": cams, "llm_adjusted": [k for k, v in cams.items() if v.get("source") == "llm_adjusted"],
            "wrist_camera": d.get("_wrist"), "missing": [c for c in L.FIXED if c not in cams]}

@_wrap
def point_at_camera(name):
    """Point the gripper (and its wrist camera) at a fixed camera ('side','back','front') using its stored 3D
    position, then GPU-detect the webcam in the wrist image and refine the aim up to 3 times. Returns the
    final wrist image (attached), the detection offset from the image centre and the angular error in degrees.
    Stays pointing at the camera (call home afterwards). Takes ~30-90 s."""
    import camera_locate as L
    out = L.point_at(str(name))
    if out.get("ok") is False: return out
    out["history"] = [{k: h.get(k) for k in ("iter", "aim", "offset")} for h in out.get("history", [])]
    return out

@_wrap
def adjust_camera_pose(name, dx_mm=0.0, dy_mm=0.0, dz_mm=0.0):
    """Shift the stored 3D centre of camera `name` by (dx_mm, dy_mm, dz_mm) in the arm frame, e.g. after a
    point_at_camera image shows the camera off-centre. Marks it source='llm_adjusted'; returns the new pose. No motion."""
    import camera_locate as L
    return L.adjust(str(name), dx_mm, dy_mm, dz_mm)

@_wrap
def locate_cameras():
    """SLOW (~10-12 minutes, moves the arm through ~14 points): re-estimate every fixed camera's 3D position
    by finding the gripper tip in each camera (open/close difference) and fitting a projective camera model.
    Overwrites the 'auto' estimates in camera_poses; ends at home. Only use when cameras were moved."""
    import camera_locate as L
    run, summ = L.locate()
    return {"run": os.path.relpath(run, HERE),
            "cameras": {k: {kk: v.get(kk) for kk in ("C_mm", "rms_px", "n_points", "model", "error")} for k, v in summ.items()}}

# ---------------------------------------------------------------- printed ArUco cubes (A, B, C: 32 mm)
@_wrap
def find_cubes():
    """Where are the printed marker cubes A, B, C? Reads their ArUco tags in the calibrated fixed camera(s).
    Returns each visible cube's table x,y (mm, arm frame), coarse yaw and which tag is on top. No motion."""
    import cubes
    r = cubes.find_cubes(cubes.preferred_cams(), save_dir=os.path.join(HERE, "captures", "cubes"))
    p = next(iter(r["paths"].values()), None)
    return {"cubes": r["cubes"], "visible": sorted(r["cubes"]), "path": p, "posix_path": p}

@_wrap
def pick_cube(cube="A", ask_help=True):
    """Pick printed cube 'A', 'B' or 'C' wherever it is (cameras find it, self-healing retries re-locate it and
    try another grip, remembering what worked). Reports lifted/holding and every attempt. If all retries miss and
    ask_help is true it asks a person out loud and tries once more; pass ask_help=false to handle failure yourself
    (e.g. with ask_for_help or a different plan)."""
    import cubepick
    return cubepick.pick_cube(str(cube).upper(), ask_help=str(ask_help).lower() not in ("false", "0", "no"))

@_wrap
def place_cube(x=None, y=None, on=None):
    """Set the held cube down gently at table point (x, y) mm, or stack it on top of cube `on` ('A'/'B'/'C')."""
    import cubepick
    return cubepick.place_cube(None if x is None else float(x), None if y is None else float(y), on=(str(on).upper() if on else None))

HELP_VOLUME = int(os.environ.get("ROARM_HELP_VOLUME", "85"))   # asking for help must carry across a loud hall

@_wrap
def ask_for_help(request="Could someone help me?", wait_s=20):
    """Ask a nearby person for help OUT LOUD (e.g. 'Could someone stand cube B upright?'), wait `wait_s` seconds,
    then compare the cubes the cameras see before vs after, so you know whether the help happened. Use it when
    a skill keeps failing for a physical reason you cannot fix (object out of reach, fallen over, stuck)."""
    import cubes
    try:
        before = {k: v["xy_mm"] for k, v in cubes.find_cubes()["cubes"].items()}
    except Exception:
        before = {}
    say(str(request)[:200], volume=HELP_VOLUME)
    time.sleep(max(3.0, min(60.0, float(wait_s))))
    try:
        after = {k: v["xy_mm"] for k, v in cubes.find_cubes()["cubes"].items()}
    except Exception:
        after = {}
    moved = {k: [before.get(k), after.get(k)] for k in set(before) | set(after)
             if k not in before or k not in after or ((before[k][0] - after[k][0]) ** 2 + (before[k][1] - after[k][1]) ** 2) ** 0.5 > 15}
    open(os.path.join(HERE, "logs", "help_requests.jsonl"), "a").write(json.dumps(
        {"time": time.strftime("%F %T"), "request": request, "changed": moved}) + "\n")
    if moved:
        say("Thank you!")
    return {"asked": request, "waited_s": wait_s, "scene_changed": bool(moved), "changes": moved, "cubes_now": after}

SKILLS = {f.__name__: f for f in (cameras, listen, say, light, light_up, rest, locate, detect, scan_table, status, home, list_poses, save_pose, goto, gripper, pick, place, look, find_color,
                                  check_scene, camera_poses, point_at_camera, adjust_camera_pose, locate_cameras,
                                  find_cubes, pick_cube, place_cube, ask_for_help)}

if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "teach_pose":
        teach_pose(*sys.argv[2:]); sys.exit(0)
    if len(sys.argv) > 2 and sys.argv[1] == "record_scene":
        print(json.dumps(record_scene(sys.argv[2]), indent=1)); sys.exit(0)
    if len(sys.argv) < 2 or sys.argv[1] not in SKILLS:
        print(json.dumps({"skills": {k: (v.__doc__ or "").strip() for k, v in SKILLS.items()}}, indent=1)); sys.exit(0)
    print(json.dumps(SKILLS[sys.argv[1]](*sys.argv[2:]), indent=1))
