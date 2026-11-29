"""Pick / place / stack the printed ArUco cubes (32 mm) anywhere on the mat - no taught poses.

  find(letter)          coarse x,y from the calibrated front camera (cubes.py), then a wrist-camera look from the
                        calibrated VIEW pose (logs/wrist_view.json) -> precise centre (≈ ±3 mm) and yaw.
  pick_cube(letter)     find -> hover -> roll the jaws square to the faces -> open ~55 mm -> descend -> close -> lift
                        -> confirm with the front camera that the cube is no longer on the table.
  place_cube(x, y | on) set the held cube DOWN (tip 2 mm above grasp height, never dropped), or on top of another cube.

Jaw-gap direction model (NOTES 2026-11-26, tool pointing down): angle = b + pi/2 + ROLL_K * roll. ROLL_K is not yet
verified (+1 assumed); the cube squares itself up between the jaws either way (open 55 mm > 45 mm diagonal).
"""
import json, math, os, time
import numpy as np, cv2
import roarm as R, kin, cubes, skills as S

HERE = os.path.dirname(os.path.abspath(__file__))
GRASP_UP_MM = 12.0          # tip height above the table at grasp (cube is 32 mm)
OPEN_MM = 55.0              # > cube diagonal 45 mm
HOVER_MM = 70.0             # tip above the cube top while hovering
A3 = 3.05                   # tool almost straight down
ROLL_K = 1.0
HELD = {"cube": None}


def _view():
    return json.load(open(os.path.join(HERE, "logs", "wrist_view.json")))


def _rot(b):
    c, s = math.cos(b), math.sin(b)
    return np.array([[c, -s], [s, c]])


def _wrist_shot(x, y, led=40):
    v = _view()
    z = R.table_z(x, y) + cubes.CUBE_MM + v["view_clear"]
    R.move_xyz(x, y, z, a3=v["view_a3"], verbose=False)
    R.send({"T": 101, "joint": 5, "rad": v["view_roll"], "spd": 0, "acc": 10}, wait=1.0)
    R.send({"T": 114, "led": led}, wait=0.6)
    f = cubes.grab(1, 15)
    R.send({"T": 114, "led": 0}, wait=0.1)
    return R.status(), f


def _wrist_locate(letter, st, f):
    """Cube centre + yaw (arm frame) from one wrist frame at the VIEW pose, or None."""
    v = _view(); A, c = np.array(v["A"]), np.array(v["c"])
    cs, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return None
    best = None
    for cc, i in zip(cs, ids.ravel()):
        if int(i) // 6 == cubes.NAMES.index(letter) and int(i) < 18:
            p = cc.reshape(4, 2); a = cv2.contourArea(p.astype(np.float32))
            if best is None or a > best[0]:
                best = (a, int(i), p)
    if best is None:
        return None
    _, tid, p = best
    Rb, T = _rot(st["b"]), np.array([st["x"], st["y"]])
    W = np.array([T + Rb @ (A @ q + c) for q in p])            # tag corners on the table plane (arm frame)
    ctr = W.mean(0)
    e = W[1] - W[0]
    side = float(np.mean(np.linalg.norm(np.roll(W, -1, 0) - W, axis=1)))
    return {"xy": [round(float(ctr[0]), 1), round(float(ctr[1]), 1)], "yaw_deg": round(cubes._fold(math.atan2(e[1], e[0])), 1),
            "tag": tid, "tag_side_mm": round(side, 1), "px": [round(float(t)) for t in p.mean(0)]}


USE_WRIST = False           # 2026-11-29: wrist VIEW offset is unreliable (looks ~70-110 mm outward; can't view cubes near
                            # the base or at the reach edge). Fresh front homography (bootstrap cam_calib) is good to ~±5 mm.

def find(letter="A", coarse=None, wrist=None):
    """Cube pose: calibrated front camera (ArUco tags), optionally refined by a wrist-camera look."""
    import wrist_calib as W
    if coarse is None:
        cc = cubes.find_cubes(cubes.preferred_cams())["cubes"].get(letter)
        if not cc:
            return {"ok": False, "error": f"cube {letter} not visible in the front camera"}
        coarse = cc["xy_mm"]
        if not (USE_WRIST if wrist is None else wrist):
            return {"ok": True, "cube": letter, "xy": cc["xy_mm"], "yaw_deg": cc["yaw_deg"], "source": "front",
                    "spread_mm": cc["spread_mm"], "n_tags": cc["n_tags"]}
    S._rise_if_low()
    v = _view()
    P = np.array(coarse, float)
    for shift, led in [((0, 0), 40), ((0, 0), 0), ((-12, 0), 0), ((0, 12), 0), ((0, -12), 0)]:
        T = W.view_tip(P, back=v["view_back"] - shift[0], side=v["view_side"] + shift[1])
        try:
            st, f = _wrist_shot(*T, led=led)
        except R.SafetyError as e:
            continue
        loc = _wrist_locate(letter, st, f)
        if loc:
            cv2.imwrite(os.path.join(HERE, "captures", "cubes", f"find_{letter}.jpg"), f)
            return {"ok": True, "cube": letter, "coarse_xy": [round(float(t), 1) for t in coarse], **loc}
    return {"ok": False, "error": f"wrist camera could not see cube {letter} near {coarse}", "coarse_xy": list(coarse)}


def _roll_for(x, y, yaw_deg):
    """Wrist roll putting the jaw gap along a face normal (yaw mod 90), choosing the candidate nearest -0.8."""
    b = math.atan2(y, x)
    base = (math.radians(yaw_deg) - b - math.pi / 2) / ROLL_K
    cands = [base + k * math.pi / 2 for k in range(-6, 7)]
    cands = [r for r in cands if R.ROLL_RANGE[0] + 0.1 <= r <= R.ROLL_RANGE[1] - 0.1]
    return min(cands, key=lambda r: abs(r + 0.8))


def _go_hover(x, y, z_top, roll):
    p = {"joints": [0, 0, 0, 0, roll, 0]}
    S._hover_with_roll(p, x, y, z_top - S.APPROACH_MM + HOVER_MM, A3)


# Crocodile gripper (measured 2026-11-29): the tool tip IS the fixed jaw; the moving jaw (~71 mm) swings OUT and DOWN when
# opened (55 mm open -> its tip ~26 mm below the tool tip; it pinned on the mat and tripped the 400 load abort).
# Roll -1.5 keeps the gap radial with the fixed jaw on the base side at any base angle (NOTES 2026-11-26).
GRASP_ROLL = -1.5
FIXED_CLEAR_MM = 8.0        # fixed jaw this far inward of the cube's near face
OPEN_GRASP_MM = 50.0        # moving jaw clears the far face by ~10 mm
JAW_LEN_MM = 71.0


def _jaw_drop(w):
    th = math.asin(min(0.99, w / JAW_LEN_MM)); return JAW_LEN_MM * (1 - math.cos(th))


HELD_OFF_RT = (-5.0, 0.0)  # VENUE, aligned by hover photos from BOTH cameras (back alone is blind along its line of sight): tip = cube centre + 5 mm radial
OPEN_GRASP_MM = 45.0        # moving jaw dips ~16 mm at this opening
GRASP_TIP_UP_MM = 17.0      # tip height above the table at grasp (jaw tips ~1 mm above the table)


PLACE_OFF_RT = (40.0, -5.0)  # VENUE, measured: once gripped, the closing jaw pushes the cube OUT - held centre = tip + 40 mm radial, -5 tangential


def _tip_for_centre(cx, cy, off=None):
    b = math.atan2(cy, cx); r, t = off or HELD_OFF_RT
    return cx - (math.cos(b) * r - math.sin(b) * t), cy - (math.sin(b) * r + math.cos(b) * t)


def _diag_roll(cx, cy, yaw_deg, k):
    """Wrist roll putting the jaw axis at 45 deg to the cube faces (corner grip). Jaw axis = b + pi/2 + k*roll (NOTES);
    GRASP_ROLL (-1.5) gives a radial jaw axis."""
    b = math.degrees(math.atan2(cy, cx))
    d = ((yaw_deg + 45.0 - b) + 45.0) % 90.0 - 45.0           # needed change of jaw angle, folded to (-45, 45]
    return max(R.ROLL_RANGE[0] + 0.1, min(R.ROLL_RANGE[1] - 0.1, GRASP_ROLL + math.radians(d) / k))


FEEL_LOG = os.path.join(HERE, "logs", "grip_feel.jsonl"); SHIFT_FILE = os.path.join(HERE, "logs", "grip_shift.json")
TOP_MM = 26.0               # contact this far above the table = a jaw on TOP of the 32 mm cube (user's observation 2026-11-29)


def _cause(d, tz):
    up = d["z"] - tz
    return ("bottom", up) if d["reached"] else (("top" if up > TOP_MM else "edge"), up)


def _descend_feeling(x, y, tz, roll):
    """Sub-skill: lower the open jaws and react to what they FEEL. Jaw on top / caught on an edge -> rise a little, shift
    sideways along the jaw gap and go down again at once (side that worked last time first). Max 3 descents."""
    try: first = json.load(open(SHIFT_FILE))["sign"]
    except Exception: first = -1.0
    b = math.atan2(y, x); ax = b + (roll - GRASP_ROLL)                     # jaw-gap direction (radial at GRASP_ROLL)
    feel = []; px, py = x, y
    for n, sh in enumerate((0.0, first * 9.0, -first * 9.0)):
        qx, qy = x + sh * math.cos(ax), y + sh * math.sin(ax)
        if n:
            with R.grasp_mode():
                R.move_xyz(px, py, tz + cubes.CUBE_MM + 22, a3=3.0, verbose=False); R.move_xyz(qx, qy, tz + cubes.CUBE_MM + 22, a3=3.0, verbose=False)
        with S._final_descent():
            d = R.guarded_descent(qx, qy, tz + GRASP_TIP_UP_MM, 3.0, step=4.0, load_stop=110)
        c, up = _cause(d, tz); px, py = qx, qy
        feel.append({"shift": sh, "cause": c, "contact_up_mm": round(up, 1), "tip": [round(qx, 1), round(qy, 1)], "reason": d["reason"]})
        if c == "bottom":
            if n: json.dump({"sign": math.copysign(1.0, sh)}, open(SHIFT_FILE, "w"))
            break
        if os.environ.get("ROARM_NARRATE") == "1" and n == 0:
            try: S.say("I feel the top. Shifting." if c == "top" else "I feel an edge. Shifting.")
            except Exception: pass
    return d, feel


def _log_grip(letter, loc, roll, k, feel, g, st, lifted):
    try:
        open(FEEL_LOG, "a").write(json.dumps({"t": time.strftime("%F %T"), "cube": letter, "xy": loc["xy"], "yaw": loc.get("yaw_deg"), "spread": loc.get("spread_mm"),
            "roll": round(roll, 3), "k": k, "feel": feel, "jaw_g": round(st["g"], 3), "width": g.get("width_mm_est"), "lifted": lifted}) + "\n")
    except Exception: pass


def _pick_once(letter="A", k=None):
    loc = find(letter)
    if not loc.get("ok"):
        return loc
    cx, cy = loc["xy"]
    x, y = _tip_for_centre(cx, cy)
    tz = R.table_z(x, y)
    roll = GRASP_ROLL if k is None else _diag_roll(cx, cy, loc.get("yaw_deg") or 0.0, k)
    R.move_xyz(x, y, tz + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    R.send({"T": 101, "joint": 5, "rad": round(roll, 3), "spd": 0, "acc": 10}, wait=0.8)
    S._open_to(R.g_for_width(OPEN_GRASP_MM))
    d, feel = _descend_feeling(x, y, tz, roll)
    x, y = feel[-1]["tip"]
    g = S.gripper("close")
    with R.grasp_mode():
        R.move_xyz(x, y, tz + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    st = R.status()
    seen = cubes.find_cubes()["cubes"].get(letter)
    on_table = bool(seen and math.hypot(seen["xy_mm"][0] - cx, seen["xy_mm"][1] - cy) < 60)   # a PUSHED cube moves 20-30 mm: still on the table
    holding = bool(g.get("holding")) and st["g"] < 2.85   # >= ~20 mm open: a cube, not a pinched edge (2.99 = false positive)
    lifted = holding and not on_table
    HELD["cube"] = letter if lifted else None
    _log_grip(letter, loc, roll, k, feel, g, st, lifted)
    return {"ok": True, "cube": letter, "lifted": lifted, "holding": holding, "still_on_table": on_table,
            "cube_xy": [cx, cy], "tip_xy": [round(x, 1), round(y, 1)], "descent": d, "feel": feel, "g": round(st["g"], 3),
            "width_mm_est": g.get("width_mm_est"), "find": loc}


RETRY_T = (8.0, 0.0)   # self-healing: tangential offsets to try in turn (re-finding the cube each time)


def pick_cube(letter="A", tries=4, ask_help=None):
    """Pick with self-healing retries: after a miss, re-locate the cube and try the next tangential offset.
    Remembers the offset that worked (logs/grasp_offset.json) and starts from it next time."""
    import json as _j
    p = os.path.join(HERE, "logs", "grasp_offset.json")
    # fixed radial roll first (6/6 at the venue), then yaw-matched rolls in both directions (0/8 when tried first)
    order = [(8.0, None), (0.0, None), (8.0, 1.0), (8.0, -1.0)]
    try:
        bb = _j.load(open(p)); best = (bb["t"], bb.get("k")); order = [best] + [o for o in order if o != best]
    except Exception:
        pass
    global HELD_OFF_RT
    attempts = []
    for t, k in order[:tries]:
        HELD_OFF_RT = (HELD_OFF_RT[0], t)
        r = _pick_once(letter, k)
        attempts.append({"t": t, "k": k, "lifted": r.get("lifted"), "holding": r.get("holding"), "cube_xy": r.get("cube_xy"),
                         "yaw": (r.get("find") or {}).get("yaw_deg")})
        if r.get("lifted"):
            if os.environ.get("ROARM_NARRATE") == "1" and len(attempts) > 1:
                try:
                    S.say(f"Got it, on try {len(attempts)}. I will remember that grip.")
                except Exception:
                    pass
            _j.dump({"t": t, "k": k, "r": HELD_OFF_RT[0], "time": time.strftime("%H:%M:%S")}, open(p, "w"))
            r["attempts"] = attempts
            return r
        if not r.get("ok", True) and "not visible" in str(r.get("error", "")):
            break
        if os.environ.get("ROARM_NARRATE") == "1":
            try:
                S.say("Missed. Looking again, and trying a new grip.")
            except Exception:
                pass
        S._open_to(R.g_for_width(OPEN_GRASP_MM))
    r["attempts"] = attempts
    # escalation: self-healing ran out -> ask a person, check the scene changed, one more try
    if not r.get("lifted") and (ASK_HELP if ask_help is None else ask_help) and r.get("ok", True):
        h = S.ask_for_help(f"I keep missing cube {letter}. Could someone stand it upright, a hand's width in front of me?", 20)
        r["asked_for_help"] = {k: h.get(k) for k in ("scene_changed", "changes")}
        if h.get("scene_changed"):
            r2 = _pick_once(letter, order[0][1])
            r2["attempts"] = attempts + [{"after_help": True, "lifted": r2.get("lifted")}]
            r2["asked_for_help"] = r["asked_for_help"]
            if r2.get("lifted"):
                HELD["cube"] = letter
            return r2
    return r


ASK_HELP = os.environ.get("ROARM_ASK_HELP", "1") == "1"


def place_cube(x=None, y=None, on=None):
    """Set the held cube down with its centre at table (x, y) mm, or stack it on cube `on`. Lowers until the cube
    is (about) resting, opens wide, lifts away, then checks where the cameras see it."""
    stack = 0.0
    if on:
        loc = find(on)
        if not loc.get("ok"):
            return loc
        x, y = loc["xy"]; stack = cubes.CUBE_MM
    tx, ty = _tip_for_centre(float(x), float(y), PLACE_OFF_RT)
    tz = R.table_z(tx, ty)
    R.move_xyz(tx, ty, tz + stack + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    R.send({"T": 101, "joint": 5, "rad": GRASP_ROLL, "spd": 0, "acc": 10}, wait=0.8)
    with S._final_descent():
        d = R.guarded_descent(tx, ty, tz + stack + 8.0, 3.0, step=4.0, load_stop=90)
        # closed-loop: with the held cube just above the table (the wand-calibration geometry) the cameras see where
        # it really is; shift by the error before letting go (the grip position varies from grasp to grasp)
        corr = []
        letter = HELD.get("cube")
        for _ in range(2 if (letter and not on) else 0):
            seen = cubes.find_cubes()["cubes"].get(letter)
            if not seen:
                break
            ex, ey = float(x) - seen["xy_mm"][0], float(y) - seen["xy_mm"][1]
            corr.append([round(ex, 1), round(ey, 1)])
            if math.hypot(ex, ey) < 6 or math.hypot(ex, ey) > 70:
                break
            st = R.status()
            R.move_xyz(st["x"], st["y"], st["z"] + 12, a3=3.0, verbose=False)
            tx, ty = st["x"] + ex, st["y"] + ey
            R.move_xyz(tx, ty, st["z"] + 12, a3=3.0, verbose=False)
            R.guarded_descent(tx, ty, tz + stack + 8.0, 3.0, step=4.0, load_stop=90)
    S._open_to(R.g_for_width(60))
    time.sleep(0.3)
    with R.grasp_mode():
        R.move_xyz(tx, ty, tz + stack + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    held, HELD["cube"] = HELD["cube"], None
    seen = cubes.find_cubes()["cubes"]
    near = {k: c["xy_mm"] for k, c in seen.items() if math.hypot(c["xy_mm"][0] - x, c["xy_mm"][1] - y) < 30}
    return {"ok": True, "placed_at": [round(float(x), 1), round(float(y), 1)], "stacked_on": on, "descent": d,
            "cubes_seen_there": near, "placed_ok": bool(near), "corrections_mm": corr}


# ------------------------------------------------------------------ visual-servo grasp (pink jaw stickers, back camera)
SERVO_CAM = "back"
SERVO_TIP_UP_MM = 42.0      # servo height: tip this far above the table (jaw tips ~ cube-top height, jaws open 45 mm)


def _pink_blobs(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    m = (((h >= 150) | (h <= 6)) & (s >= 110) & (v >= 110)).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, cents = cv2.connectedComponentsWithStats(m)
    return [(cents[i], int(stats[i, cv2.CC_STAT_AREA])) for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= 25]


def _servo_obs(letter):
    """Back-camera frame -> (jaw midpoint xy, cube xy) on the tag plane, both through the same homography."""
    cfg = json.load(open(cubes.TAG_H))[SERVO_CAM]
    H = np.array(cfg["H_px_to_xy_tagplane"])
    img = cubes.grab(cfg["idx"], 8)
    cs, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return None, img
    pts = [cc.reshape(4, 2).mean(0) for cc, i in zip(cs, ids.ravel()) if int(i) // 6 == cubes.NAMES.index(letter) and int(i) < 18]
    if not pts:
        return None, img
    C = np.mean(pts, axis=0)
    blobs = sorted([b for b in _pink_blobs(img) if np.linalg.norm(b[0] - C) < 170], key=lambda b: -b[1])[:2]
    if len(blobs) < 2:
        return {"cube_px": C.tolist(), "pink": len(blobs)}, img
    P = (blobs[0][0] + blobs[1][0]) / 2
    m = lambda q: cv2.perspectiveTransform(np.array([[q]], float), H)[0, 0]
    return {"cube_px": C.tolist(), "jaw_px": P.tolist(), "d_xy": (m(C) - m(P)).tolist()}, img


def servo_pick(letter="B", iters=4, gain=0.8, tol=3.0):
    loc = find(letter)
    if not loc.get("ok"):
        return loc
    x, y = _tip_for_centre(*loc["xy"])
    tz = R.table_z(x, y)
    R.move_xyz(x, y, tz + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    R.send({"T": 101, "joint": 5, "rad": GRASP_ROLL, "spd": 0, "acc": 10}, wait=0.8)
    S._open_to(R.g_for_width(OPEN_GRASP_MM))
    log = []
    with S._final_descent():
        R.move_xyz(x, y, tz + SERVO_TIP_UP_MM, a3=3.0, verbose=False)
        for k in range(iters):
            o, img = _servo_obs(letter)
            cv2.imwrite(os.path.join(HERE, "captures", "cubes", f"servo_{k}.jpg"), img)
            if not o or "d_xy" not in o:
                log.append({"k": k, "obs": o}); break
            d = np.array(o["d_xy"]); log.append({"k": k, "d_mm": [round(float(v), 1) for v in d], "tip": [round(x, 1), round(y, 1)]})
            if np.linalg.norm(d) < tol:
                break
            x, y = x + gain * d[0], y + gain * d[1]
            R.move_xyz(x, y, tz + SERVO_TIP_UP_MM, a3=3.0, verbose=False)
        dsc = R.guarded_descent(x, y, tz + GRASP_TIP_UP_MM, 3.0, step=4.0, load_stop=110)
    g = S.gripper("close")
    with R.grasp_mode():
        R.move_xyz(x, y, tz + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    st = R.status()
    seen = cubes.find_cubes()["cubes"].get(letter)
    cx, cy = loc["xy"]
    on_table = bool(seen and math.hypot(seen["xy_mm"][0] - cx, seen["xy_mm"][1] - cy) < 60)   # a PUSHED cube moves 20-30 mm: still on the table
    holding = bool(g.get("holding")) and st["g"] < 2.85   # >= ~20 mm open: a cube, not a pinched edge (2.99 = false positive)
    return {"ok": True, "cube": letter, "lifted": holding and not on_table, "holding": holding, "still_on_table": on_table,
            "servo": log, "descent": dsc, "g": round(st["g"], 3), "width_mm_est": g.get("width_mm_est")}


def pull_in(letter="B", target_r=205.0):
    """Sub-skill: drag a cube towards the base. Closed jaws go down BEHIND it (outer side), pull along the radius, lift, re-check."""
    import kin
    loc = find(letter)
    if not loc.get("ok"): return loc
    cx, cy = loc["xy"]; r0 = math.hypot(cx, cy); b = math.atan2(cy, cx); u = (math.cos(b), math.sin(b))
    if r0 <= target_r + 10: return {"ok": True, "moved": False, "r": round(r0)}
    r_start, r_end = r0 + 40.0, target_r + 24.0; plan = None
    for a3 in (3.0, 2.85, 2.7, 2.55, 2.4, 2.25):
        try:
            with R.grasp_mode():
                for rr in np.linspace(r_start, r_end, 12):
                    for up in (16.0, 60.0):
                        tx, ty = rr * u[0], rr * u[1]; R.check_pose(list(kin.ik(tx, ty, R.table_z(tx, ty) + up, a3)))
            plan = a3; break
        except (ValueError, R.SafetyError) as e: why = str(e)
    if plan is None: return {"ok": False, "error": f"cannot reach behind the cube at r={r0:.0f}: {why}"}
    P = lambda rr, up: (rr * u[0], rr * u[1], R.table_z(rr * u[0], rr * u[1]) + up)
    R.send({"T": 101, "joint": 6, "rad": 3.1, "spd": 0, "acc": 10}, wait=.6); R.send({"T": 101, "joint": 5, "rad": GRASP_ROLL, "spd": 0, "acc": 10}, wait=.6)
    S._rise_if_low()
    with R.grasp_mode():
        R.move_xyz(*P(r_start, 75.0 if plan > 2.6 else 60.0), a3=plan, verbose=False)
        for up in (45.0, 30.0, 17.0): R.move_xyz(*P(r_start, up), a3=plan, verbose=False)
        for rr in np.linspace(r_start, r_end, max(4, int((r_start - r_end) / 12))): R.move_xyz(*P(rr, 17.0), a3=plan, verbose=False, tries=1)
        R.move_xyz(*P(r_end + 12, 17.0), a3=plan, verbose=False); R.move_xyz(*P(r_end + 12, 65.0), a3=plan, verbose=False)
    after = find(letter); r1 = math.hypot(*after["xy"]) if after.get("ok") else None
    return {"ok": True, "moved": bool(r1 and r0 - r1 > 15), "r_before": round(r0), "r_after": r1 and round(r1), "a3": plan}


if __name__ == "__main__":
    import sys
    st = R.status(); R.seed_last_cmd(st)
    cmd = sys.argv[1]
    if cmd == "find":
        print(json.dumps(find(sys.argv[2] if len(sys.argv) > 2 else "A")))
    elif cmd == "pick":
        print(json.dumps(pick_cube(sys.argv[2] if len(sys.argv) > 2 else "A")))
    elif cmd == "place":
        print(json.dumps(place_cube(float(sys.argv[2]), float(sys.argv[3]))))
    elif cmd == "pull":
        _f = cubes.find_cubes_tagplane; cubes.find_cubes = lambda *a, **k: _f(["front"])
        print(json.dumps(pull_in(sys.argv[2] if len(sys.argv) > 2 else "B")))
    elif cmd == "servo":
        print(json.dumps(servo_pick(sys.argv[2] if len(sys.argv) > 2 else "B")))
    elif cmd == "stack":
        print(json.dumps(place_cube(on=sys.argv[2])))
