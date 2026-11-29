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


HELD_OFF_RT = (20.0, -22.0)  # VENUE, tuned by hover photos 2026-11-29 ~12:50: tip = cube centre - 20 mm radial, +22 mm tangential (cube centre = tip + (20, -22) in the radial frame)
OPEN_GRASP_MM = 45.0        # moving jaw dips ~16 mm at this opening
GRASP_TIP_UP_MM = 17.0      # tip height above the table at grasp (jaw tips ~1 mm above the table)


def _tip_for_centre(cx, cy):
    b = math.atan2(cy, cx); r, t = HELD_OFF_RT
    return cx - (math.cos(b) * r - math.sin(b) * t), cy - (math.sin(b) * r + math.cos(b) * t)


def _pick_once(letter="A"):
    loc = find(letter)
    if not loc.get("ok"):
        return loc
    cx, cy = loc["xy"]
    x, y = _tip_for_centre(cx, cy)
    tz = R.table_z(x, y)
    R.move_xyz(x, y, tz + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    R.send({"T": 101, "joint": 5, "rad": GRASP_ROLL, "spd": 0, "acc": 10}, wait=0.8)
    S._open_to(R.g_for_width(OPEN_GRASP_MM))
    with S._final_descent():
        d = R.guarded_descent(x, y, tz + GRASP_TIP_UP_MM, 3.0, step=4.0, load_stop=110)
    g = S.gripper("close")
    with R.grasp_mode():
        R.move_xyz(x, y, tz + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    st = R.status()
    seen = cubes.find_cubes()["cubes"].get(letter)
    on_table = bool(seen and math.hypot(seen["xy_mm"][0] - cx, seen["xy_mm"][1] - cy) < 25)
    holding = bool(g.get("holding")) and st["g"] < 3.05
    lifted = holding and not on_table
    HELD["cube"] = letter if lifted else None
    return {"ok": True, "cube": letter, "lifted": lifted, "holding": holding, "still_on_table": on_table,
            "cube_xy": [cx, cy], "tip_xy": [round(x, 1), round(y, 1)], "descent": d, "g": round(st["g"], 3),
            "width_mm_est": g.get("width_mm_est"), "find": loc}


RETRY_T = (-22.0, -10.0, -34.0, -16.0)   # self-healing: tangential offsets to try in turn (re-finding the cube each time)


def pick_cube(letter="A", tries=4):
    """Pick with self-healing retries: after a miss, re-locate the cube and try the next tangential offset.
    Remembers the offset that worked (logs/grasp_offset.json) and starts from it next time."""
    import json as _j
    p = os.path.join(HERE, "logs", "grasp_offset.json")
    order = list(RETRY_T)
    try:
        best = _j.load(open(p))["t"]; order = [best] + [t for t in order if t != best]
    except Exception:
        pass
    global HELD_OFF_RT
    attempts = []
    for t in order[:tries]:
        HELD_OFF_RT = (HELD_OFF_RT[0], t)
        r = _pick_once(letter)
        attempts.append({"t": t, "lifted": r.get("lifted"), "holding": r.get("holding"), "cube_xy": r.get("cube_xy")})
        if r.get("lifted"):
            _j.dump({"t": t, "r": HELD_OFF_RT[0], "time": time.strftime("%H:%M:%S")}, open(p, "w"))
            r["attempts"] = attempts
            return r
        if not r.get("ok", True) and "not visible" in str(r.get("error", "")):
            break
        S._open_to(R.g_for_width(OPEN_GRASP_MM))
    r["attempts"] = attempts
    return r


def place_cube(x=None, y=None, on=None):
    """Set the held cube down with its centre at table (x, y) mm, or stack it on cube `on`. Lowers until the cube
    is (about) resting, opens wide, lifts away, then checks where the cameras see it."""
    stack = 0.0
    if on:
        loc = find(on)
        if not loc.get("ok"):
            return loc
        x, y = loc["xy"]; stack = cubes.CUBE_MM
    tx, ty = _tip_for_centre(float(x), float(y))
    tz = R.table_z(tx, ty)
    R.move_xyz(tx, ty, tz + stack + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    R.send({"T": 101, "joint": 5, "rad": GRASP_ROLL, "spd": 0, "acc": 10}, wait=0.8)
    with S._final_descent():
        d = R.guarded_descent(tx, ty, tz + stack + 8.0, 3.0, step=4.0, load_stop=90)
    S._open_to(R.g_for_width(60))
    time.sleep(0.3)
    with R.grasp_mode():
        R.move_xyz(tx, ty, tz + stack + cubes.CUBE_MM + HOVER_MM, a3=3.0, verbose=False)
    held, HELD["cube"] = HELD["cube"], None
    seen = cubes.find_cubes()["cubes"]
    near = {k: c["xy_mm"] for k, c in seen.items() if math.hypot(c["xy_mm"][0] - x, c["xy_mm"][1] - y) < 30}
    return {"ok": True, "placed_at": [round(float(x), 1), round(float(y), 1)], "stacked_on": on, "descent": d,
            "cubes_seen_there": near, "placed_ok": bool(near)}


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
    elif cmd == "stack":
        print(json.dumps(place_cube(on=sys.argv[2])))
