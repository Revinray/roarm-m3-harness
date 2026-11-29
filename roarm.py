"""RoArm-M3 helper. Runs under *Windows* Python (needs COM port + webcam access).

From WSL:   ./arm status | home | send '{"T":105}' | snap [file] | log [secs]
Direct:     python.exe roarm.py <cmd> ...

Serial: COM4 @ 115200, newline-terminated JSON. DTR/RTS are forced low *before*
opening so the ESP32 is not reset on connect (a reset re-runs the boot homing).
"""
import json
import math
import os
import sys
import time

BAUD = 115200
HERE = os.path.dirname(os.path.abspath(__file__))


def _setup_port():
    """Serial port: env ROARM_PORT > setup_active.json (written by `./bootstrap connect`) > COM4."""
    try:
        return json.load(open(os.path.join(HERE, "setup_active.json")))["port"]
    except Exception:
        return "COM4"


PORT = os.environ.get("ROARM_PORT") or _setup_port()
CAPTURES = os.path.join(HERE, "captures")


def open_serial():
    import serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = PORT, BAUD, 0.1
    s.dtr = False
    s.rts = False
    s.open()
    time.sleep(0.2)
    s.reset_input_buffer()
    return s


def send(cmd, wait=1.0):
    """Send one JSON command; return list of lines received within `wait` s."""
    if isinstance(cmd, dict):
        cmd = json.dumps(cmd, separators=(",", ":"))
    with open_serial() as s:
        s.write((cmd + "\n").encode())
        end, buf = time.time() + wait, b""
        while time.time() < end:
            buf += s.read(4096)
    return [l for l in buf.decode(errors="replace").splitlines() if l.strip()]


def status():
    for line in send({"T": 105}):
        if line.startswith('{"T":1051'):
            return json.loads(line)
    raise RuntimeError("no T:1051 feedback received")


# ---- Safety envelope (mm, arm frame: +x forward toward monitor, +y toward laptop cam, +z up)
# Monitor is ~150 mm beyond home tip (x≈346). Table objects top out around z≈+30 (pen) — rough.
# Tighten/loosen ONLY with evidence, and record the reason in NOTES.md.
# Setup 2 provisional floor: the base sits on the table, so the table height in the arm frame barely
# changes when the arm is moved (setup 1: z -115...-129). z >= -50 keeps >= 65 mm above it until re-taught.
LIMITS = {"x": (120.0, 400.0), "y": (-300.0, 300.0), "z": (-50.0, 330.0)}
STEP_MM = 20.0
MIN_RADIUS_MM = 120.0          # max Cartesian step per command
MIN_V = 11.0            # abort below this supply voltage
MAX_LOAD = 400          # abort if any |joint load| exceeds this (home holding ~20–140)


class SafetyError(RuntimeError):
    pass


# Table floor from the user's hand-taught plane (logs/teach_points.json 'table'), 2026-11-25:
# 8 points, flat within 2.6 mm, z ≈ -123 near base rising to ≈ -106 at x≈400 (3.2° tilt in arm frame).
FLOOR_MARGIN_MM = 25.0   # clearance above the table for the tip; jaws/body may hang lower when not pointing down


def _load_table():
    try:
        pl = json.load(open(os.path.join(HERE, "logs", "teach_points.json")))["table"]["plane"]
        return pl["point"], pl["normal"]
    except Exception:
        return None


TABLE = _load_table()


def _load_table_model():
    """Optional plane + radial term from ./bootstrap table: z = a x + b y + c + k*hypot(x, y). The touch probes show
    contacts ~3 mm higher at r 215 than at r 165 in EVERY direction (arm-frame cone: likely a small shoulder-zero /
    FK error), which a plane cannot represent."""
    try:
        m = json.load(open(os.path.join(HERE, "logs", "teach_points.json")))["table"]["plane"].get("radial_model")
        return m["coef"] if m else None
    except Exception:
        return None


TABLE_MODEL = _load_table_model()

# Keep-out planes from the user's hand-taught surfaces (logs/teach_points.json): every entry except
# 'table' is an obstacle face. The tip must stay KEEPOUT_MARGIN_MM on the arm-base side of each plane.
# If an entry's points are (nearly) collinear or horizontal — e.g. only a laptop's front edge was
# touched — a VERTICAL plane through their best-fit line is used instead.
KEEPOUT_MARGIN_MM = 50.0
SCREEN_MARGIN_MM = KEEPOUT_MARGIN_MM      # backward-compatible name


def _vertical_plane(pts):
    import numpy as np
    P = np.array(pts, float)
    c = P.mean(0)
    d = np.linalg.svd(P[:, :2] - c[:2])[2][0]          # main direction of the edge in xy
    n = np.array([-d[1], d[0], 0.0])
    return c.tolist(), n.tolist()


def _load_keepouts():
    out = {}
    try:
        data = json.load(open(os.path.join(HERE, "logs", "teach_points.json")))
    except Exception:
        return out
    for name, d in data.items():
        if name == "table" or len(d.get("points", [])) < 2:
            continue
        pl = d.get("plane")
        if pl is None or pl.get("tilt_deg", 90) < 30 or pl.get("max_resid_mm", 0) > 15:
            c, n = _vertical_plane(d["points"])
            kind = "vertical-through-edge"
        else:
            c, n = pl["point"], list(pl["normal"])
            kind = "fitted"
        if (0 - c[0]) * n[0] + (0 - c[1]) * n[1] + (0 - c[2]) * n[2] < 0:
            n = [-v for v in n]                              # point toward the arm base
        out[name] = (tuple(c), n, kind)
    return out


KEEPOUTS = _load_keepouts()
SCREEN = (KEEPOUTS["screen"][0], KEEPOUTS["screen"][1]) if "screen" in KEEPOUTS else None


def keepout_dists(x, y, z):
    """{name: signed distance mm (+ = arm side)} for every taught obstacle plane."""
    return {k: (x - c[0]) * n[0] + (y - c[1]) * n[1] + (z - c[2]) * n[2] for k, (c, n, _) in KEEPOUTS.items()}


def screen_dist(x, y, z):
    return keepout_dists(x, y, z).get("screen")


def table_z(x, y):
    """Table height under (x,y) from the taught plane, or None if not taught."""
    if TABLE is None:
        return None
    if TABLE_MODEL:
        a, b, c, k = TABLE_MODEL
        return a * x + b * y + c + k * math.hypot(x, y)
    (cx, cy, cz), (nx, ny, nz) = TABLE
    return cz - (nx * (x - cx) + ny * (y - cy)) / nz


def floor_z(x, y):
    tz = table_z(x, y)
    return LIMITS["z"][0] if tz is None else tz + FLOOR_MARGIN_MM


def check_target(x, y, z):
    lo, hi = LIMITS["x"]
    # setup 2 (user: "free reign"): keep the tip >= 120 mm from the base axis instead of x >= 120,
    # so the arm may work to the sides/behind; x <= 400 still applies until a front obstacle is taught.
    if math.hypot(x, y) < MIN_RADIUS_MM or ("screen" not in KEEPOUTS and x > hi):
        raise SafetyError(f"({x:.0f},{y:.0f}) radius {math.hypot(x, y):.0f} < {MIN_RADIUS_MM} or x > {hi}")
    for name, d in keepout_dists(x, y, z).items():
        if d < KEEPOUT_MARGIN_MM:
            raise SafetyError(f"{d:.0f} mm from {name} (< {KEEPOUT_MARGIN_MM:.0f})")
    lo, hi = LIMITS["y"]
    if not lo <= y <= hi:
        raise SafetyError(f"y={y:.1f} outside safe range [{lo}, {hi}]")
    fz = floor_z(x, y)
    if z < fz:
        raise SafetyError(f"z={z:.1f} below floor {fz:.1f} (table+{FLOOR_MARGIN_MM:.0f} mm)")
    if z > LIMITS["z"][1]:
        raise SafetyError(f"z={z:.1f} above ceiling {LIMITS['z'][1]}")


def check_health(st):
    if st["v"] / 100 < MIN_V:
        raise SafetyError(f"supply {st['v']/100:.2f} V < {MIN_V} V")
    loads = {k: st["t" + k] for k in "BSETRG"}
    bad = {k: v for k, v in loads.items() if abs(v) > MAX_LOAD and k != "G"}
    if bad:
        raise SafetyError(f"joint load over {MAX_LOAD}: {bad}")
    if not all(st["torswitch" + k] for k in "BSETR"):
        raise SafetyError("torque is off on a joint")


# Joint ranges verified on hardware (rad). Widen only with probe evidence (probe_limits.py).
JOINT_RANGE = {"b": (-2.6, 2.6), "s": (-0.85, 0.75), "e": (1.25, 2.85), "t": (-0.8, 1.2)}   # verified by probes, see NOTES
ROLL_RANGE = (-2.6, 2.6)   # wrist roll used safely so far: -2.37 (taught) ... +1.5


def check_roll(r):
    if not ROLL_RANGE[0] <= float(r) <= ROLL_RANGE[1]:
        raise SafetyError(f"wrist roll {float(r):.2f} outside {ROLL_RANGE}")


JOINT_ID = {"b": 1, "s": 2, "e": 3, "t": 4, "r": 5, "g": 6}


SAG = (0.0, 0.03, 0.08, 0.03)  # worst-case gravity sag (rad) b,s,e,t — widened in heartbeat #6 after a 3 mm floor overshoot
SAG_MARGIN_MM = 10.0           # extra clearance required on the sagged prediction
SAG_CHECK = True               # probe_table turns this off temporarily (contact detection guards the descent)


def check_pose(q):
    """FK-check a commanded pose AND its gravity-sagged version against LIMITS (sag dropped tip 28 mm once)."""
    import kin
    check_joints(q)
    check_target(*kin.fk(*q))
    if not SAG_CHECK:
        return
    x, y, z = kin.fk(*[a + d for a, d in zip(q, SAG)])
    m = SAG_MARGIN_MM
    ds = keepout_dists(x, y, z)
    too_front = (x > LIMITS["x"][1] - m) if "screen" not in KEEPOUTS else any(v < KEEPOUT_MARGIN_MM + m for v in ds.values())
    if z < floor_z(x, y) + m or too_front:
        raise SafetyError(f"sagged pose ({x:.0f},{y:.0f},{z:.0f}) within {m:.0f} mm of floor/front limit")
    check_target(x, y, z)


def check_joints(q):
    for k, v in zip("bset", q):
        lo, hi = JOINT_RANGE[k]
        if not lo <= v <= hi:
            raise SafetyError(f"joint {k}={v:.3f} outside range [{lo}, {hi}]")


_LAST_CMD = None          # last commanded (b,s,e,t) — used to check the partially-updated poses in between


def _partial_ok(seq):
    import kin
    try:
        for q in seq:
            check_joints(q); check_target(*kin.fk(*q))
        return True
    except SafetyError:
        return False


def seed_last_cmd(st):
    """Start intermediate-pose checking from the arm's measured joints (fresh process / new session)."""
    global _LAST_CMD
    _LAST_CMD = [st[k] for k in "bset"]


def _send_joints(s, q, acc=10):
    """Send b,s,e,t goals one joint at a time (the firmware takes one joint per command). Every partially
    updated pose in between is checked too (review finding: individually safe poses can have an unsafe
    mixed intermediate); if the default order fails, try other orders; if none is safe, refuse."""
    global _LAST_CMD
    import itertools
    q = [float(v) for v in q]
    prev = list(_LAST_CMD) if _LAST_CMD is not None else list(q)
    order = None
    for perm in [(0, 1, 2, 3), (3, 2, 1, 0), (0, 3, 1, 2), (0, 3, 2, 1), (3, 0, 1, 2)] + list(itertools.permutations(range(4))):
        cur, seq = list(prev), []
        for i in perm:
            cur[i] = q[i]; seq.append(list(cur))
        if _partial_ok(seq):
            order = perm; break
    if order is None:
        raise SafetyError("no joint send order keeps every intermediate pose inside limits")
    for i in order:
        k = "bset"[i]
        s.write((json.dumps({"T": 101, "joint": JOINT_ID[k], "rad": round(q[i], 4), "spd": 0, "acc": int(acc)},
                            separators=(",", ":")) + "\n").encode())
        time.sleep(0.03)
    _LAST_CMD = q


def _settle(s, timeout=5.0, tol=0.3):
    prev, t0 = _query(s), time.time()
    while time.time() - t0 < timeout:
        time.sleep(0.25)
        cur = _query(s)
        if cur and prev and max(abs(cur[k] - prev[k]) for k in "xyz") < tol:
            return cur
        prev = cur or prev
    return prev


APPROACH = (0.0, -0.06, -0.08, 0.0)   # pre-approach offset: finish every move travelling "downhill" (+s, +e) — heartbeat #7


def move_joints(q_goal, s=None, verbose=True, approach=True):
    """Joint-space move to (b,s,e,t). EVERY intermediate pose is FK-checked against LIMITS
    and JOINT_RANGE before anything is sent; steps sized so the tip moves <= STEP_MM."""
    import kin
    own = s is None
    s = s or open_serial()
    try:
        st = _query(s); check_health(st)
        seed_last_cmd(st)
        q0 = [st[k] for k in "bset"]
        check_pose(q_goal)
        # choose step count from FK path length
        n, path = 1, None
        while True:
            path = [[a + (b - a) * i / n for a, b in zip(q0, q_goal)] for i in range(1, n + 1)]
            pts = [kin.fk(*q0)] + [kin.fk(*q) for q in path]
            if max(math.dist(pts[i], pts[i + 1]) for i in range(n)) <= STEP_MM or n > 200:
                break
            n *= 2
        for q in path:                       # pre-check the whole path first (incl. sag)
            check_pose(q)
        pre = [a + d for a, d in zip(q_goal, APPROACH)] if approach else None
        if pre is not None:
            try:
                check_pose(pre)
            except SafetyError:
                pre = None                    # can't pre-approach safely; accept backlash
        for q in path[:-1]:
            _send_joints(s, q)
            time.sleep(0.15)
        if pre is not None:
            _send_joints(s, pre); _settle(s, timeout=3)
        _send_joints(s, q_goal)
        cur = _settle(s); check_health(cur)
        return cur
    finally:
        if own:
            s.close()


import contextlib


@contextlib.contextmanager
def grasp_mode():
    """User-approved (2026-11-25) reduced margins for the FINAL slow descent onto a known object only:
    tip may go to table + 10 mm, no extra sag margin. Always restores the normal margins."""
    global FLOOR_MARGIN_MM, SAG_MARGIN_MM
    saved = (FLOOR_MARGIN_MM, SAG_MARGIN_MM)
    FLOOR_MARGIN_MM, SAG_MARGIN_MM = 10.0, 0.0
    try:
        yield
    finally:
        FLOOR_MARGIN_MM, SAG_MARGIN_MM = saved


def move_xyz(x, y, z, a3=None, verbose=True, tol=2.0, tries=4):
    """Move tip to (x,y,z) with own IK + joint moves, then closed-loop correct on measured xyz.
    a3 = absolute tool angle from vertical (rad); default keeps the current one."""
    import kin
    check_target(x, y, z)
    with open_serial() as s:
        st = _query(s); check_health(st)
        seed_last_cmd(st)
        a3 = kin.tool_angle(st["s"], st["e"], st["t"]) if a3 is None else a3
        aim = [x, y, z]
        for k in range(tries + 1):
            try:
                q = kin.ik(*aim, a3)
            except ValueError as e:
                raise SafetyError(str(e))
            cur = move_joints(q, s=s, verbose=verbose)
            err = [x - cur["x"], y - cur["y"], z - cur["z"]]
            e = max(abs(v) for v in err)
            if verbose:
                print(f"  pass {k}: at ({cur['x']:.1f},{cur['y']:.1f},{cur['z']:.1f})  err {e:.1f} mm")
            if e <= tol:
                break
            aim = [a + d for a, d in zip(aim, err)]   # aim may leave the box slightly; real target is inside
        cur["_err_mm"] = round(e, 1)
        return cur


CAMERAS_FILE = os.path.join(HERE, "cameras.json")   # {"phone": "http://<ip>:8080/shot.jpg", ...}


def _camera_source(cam):
    """cam: int (local webcam index), a URL, or a name from cameras.json."""
    if isinstance(cam, str) and not cam.isdigit() and "://" not in cam:
        cam = json.load(open(CAMERAS_FILE))[cam]
    return int(cam) if isinstance(cam, str) and cam.isdigit() else cam


# Gripper tip-to-tip opening vs g (camera-measured 2026-11-25, ±5 mm). Crocodile jaw: the gap
# further back from the tips is smaller. 3.13 = closed.
GRIP_TABLE = [(3.13, 0.0), (2.8, 27.0), (2.5, 47.0), (2.2, 59.0), (1.9, 76.0), (1.6, 90.0)]


def g_for_width(mm):
    """g value giving roughly `mm` tip-to-tip opening (linear interpolation of GRIP_TABLE)."""
    t = GRIP_TABLE
    if mm <= 0:
        return t[0][0]
    for (g1, w1), (g2, w2) in zip(t, t[1:]):
        if w1 <= mm <= w2:
            return g1 + (g2 - g1) * (mm - w1) / (w2 - w1)
    return t[-1][0]


def snap(path=None, cam=0):
    import cv2
    os.makedirs(CAPTURES, exist_ok=True)
    path = path or os.path.join(CAPTURES, time.strftime("snap_%Y%m%d_%H%M%S.jpg"))
    src = _camera_source(cam)
    if isinstance(src, str) and src.startswith("http") and src.endswith((".jpg", ".jpeg")):
        import urllib.request
        import numpy as np
        data = urllib.request.urlopen(src, timeout=5).read()   # single-frame endpoint (e.g. IP Webcam /shot.jpg)
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError(f"could not decode image from {src}")
        cv2.imwrite(path, frame)
        return path
    if not isinstance(src, int):                              # MJPEG / RTSP stream URL
        cap = cv2.VideoCapture(src)
        for _ in range(5):
            ok, frame = cap.read()
        cap.release()
        if not ok:
            raise RuntimeError(f"no frame from {src}")
        cv2.imwrite(path, frame)
        return path
    cap = cv2.VideoCapture(src, cv2.CAP_DSHOW)
    if not cap.isOpened():
        raise RuntimeError(f"camera {cam} not available")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    for _ in range(15):  # let auto-exposure settle
        ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError("failed to read frame")
    cv2.imwrite(path, frame)
    return path


# ---- Teach mode: torque off, user moves arm by hand, record points --------------------
TEACH_FLAG = os.path.join(HERE, "logs", "TEACH_ACTIVE")   # heartbeat must not move while this exists
TEACH_FILE = os.path.join(HERE, "logs", "teach_points.json")


def _query(s, tries=3, window=1.0):
    """One T:105 feedback read on an open port; retries (firmware can be slow right after T:210)."""
    for _ in range(tries):
        s.reset_input_buffer()
        s.write(b'{"T":105}\n')
        end, buf = time.time() + window, b""
        while time.time() < end:
            buf += s.read(4096)
            for line in buf.decode(errors="replace").splitlines():
                line = line.strip()
                if line.startswith('{"T":1051') and line.endswith("}"):
                    try:
                        return json.loads(line)
                    except ValueError:
                        pass
    return None


def hold_here(s, st):
    """Make the firmware's goal = current pose so nothing jumps after torque comes back."""
    for j, k in zip(range(1, 7), "bsetrg"):
        s.write((json.dumps({"T": 101, "joint": j, "rad": round(st[k], 4), "spd": 0, "acc": 10},
                            separators=(",", ":")) + "\n").encode())
        time.sleep(0.05)


def fit_plane(pts):
    import numpy as np
    P = np.array(pts, float)
    c = P.mean(0)
    n = np.linalg.svd(P - c)[2][-1]
    if n[2] < 0:
        n = -n
    resid = (P - c) @ n
    return {"point": c.round(2).tolist(), "normal": n.round(5).tolist(),
            "tilt_deg": round(float(np.degrees(np.arccos(abs(n[2])))), 2),
            "max_resid_mm": round(float(abs(resid).max()), 2),
            "z_at_origin": round(float(c[2] + (n[0] * c[0] + n[1] * c[1]) / n[2]), 2)}


def teach(name):
    import threading
    os.makedirs(os.path.dirname(TEACH_FLAG), exist_ok=True)
    print(f"TEACH '{name}': HOLD THE FOREARM NOW — torque goes off and the arm will sag.")
    input("Press Enter when you are holding it... ")
    open(TEACH_FLAG, "w").write(time.strftime("%F %T"))
    pts, cmds = [], []
    threading.Thread(target=lambda: [cmds.append(l.strip()) for l in sys.stdin], daemon=True).start()
    with open_serial() as s:
        try:
            s.write(b'{"T":210,"cmd":0}\n'); time.sleep(0.5)
            st = _query(s)
            if st and any(st["torswitch" + k] for k in "BSETR"):
                print("WARNING: torque still reported ON — teach command may not be supported.")
            print("Move the tip by hand. Enter = record point, 'u' = undo, 'q' + Enter = finish.")
            while True:
                st = _query(s, tries=1) or st
                if st is None:
                    sys.stdout.write("\r  (waiting for feedback...)   "); sys.stdout.flush()
                    time.sleep(0.2); continue
                sys.stdout.write(f"\r  tip ({st['x']:7.1f},{st['y']:7.1f},{st['z']:7.1f}) mm  "
                                 f"points={len(pts)}   "); sys.stdout.flush()
                while cmds:
                    c = cmds.pop(0)
                    if c == "q":
                        raise StopIteration
                    if c == "u" and pts:
                        print(f"\n  removed {pts.pop()}")
                    elif c == "" and st is not None:
                        p = [round(st[k], 1) for k in "xyz"]
                        pts.append(p); print(f"\n  recorded #{len(pts)}: {p}")
                time.sleep(0.15)
        except (StopIteration, KeyboardInterrupt):
            pass
        finally:
            print("\nKeep holding — re-enabling torque at the current pose...")
            cur = _query(s, tries=5)
            if cur is None:
                print("!! No feedback — NOT re-enabling torque (it could jump to an old goal).\n"
                      "!! Arm stays limp. Rest it somewhere safe and run:  ./arm torque on")
            else:
                hold_here(s, _query(s, tries=3) or cur); time.sleep(0.05)
                s.write(b'{"T":210,"cmd":1}\n'); time.sleep(0.5)
                os.remove(TEACH_FLAG) if os.path.exists(TEACH_FLAG) else None
                print("Torque ON at current pose. You can let go.")
    data = json.load(open(TEACH_FILE)) if os.path.exists(TEACH_FILE) else {}
    entry = {"points": pts, "time": time.strftime("%F %T")}
    if len(pts) >= 3:
        entry["plane"] = fit_plane(pts)
        print("plane:", entry["plane"])
    data[name] = entry
    json.dump(data, open(TEACH_FILE, "w"), indent=1)
    print(f"saved {len(pts)} points to {TEACH_FILE} as '{name}'")


def fmt_status(st):
    j = {k: round(st[k], 3) for k in "bsetrg"}
    t = {k: st["t" + k.upper()] for k in "bsetrg"}
    return (f"V={st['v']/100:.2f}  xyz=({st['x']:.1f}, {st['y']:.1f}, {st['z']:.1f}) mm\n"
            f"joints(rad) {j}\nload        {t}\n"
            f"torque on   {all(st['torswitch' + k.upper()] for k in 'bsetrg')}")


def main(argv):
    cmd = argv[1] if len(argv) > 1 else "status"
    if cmd == "status":
        print(fmt_status(status()))
    elif cmd == "raw":
        print(json.dumps(status()))
    elif cmd == "home":
        print("\n".join(send({"T": 100}, wait=4.0)) or "(no output)")
        print(fmt_status(status()))
    elif cmd == "send":
        print("\n".join(send(argv[2], wait=float(argv[3]) if len(argv) > 3 else 1.0)))
    elif cmd == "log":
        with open_serial() as s:
            end = time.time() + float(argv[2] if len(argv) > 2 else 5)
            while time.time() < end:
                d = s.read(4096)
                if d:
                    sys.stdout.write(d.decode(errors="replace")); sys.stdout.flush()
    elif cmd == "xyz":   # xyz X Y Z [pitch]
        try:
            st = move_xyz(*map(float, argv[2:5]), a3=float(argv[5]) if len(argv) > 5 else None)
            print(fmt_status(st)); print(f"final error {st['_err_mm']} mm")
        except SafetyError as e:
            sys.exit(f"SAFETY STOP: {e}")
    elif cmd == "joints":   # joints B S E T  (rad, FK-checked)
        try:
            print(fmt_status(move_joints([float(v) for v in argv[2:6]])))
        except SafetyError as e:
            sys.exit(f"SAFETY STOP: {e}")
    elif cmd == "rel":   # rel dX dY dZ  (relative to current tip)
        st = status()
        try:
            st = move_xyz(st["x"] + float(argv[2]), st["y"] + float(argv[3]), st["z"] + float(argv[4]))
            print(fmt_status(st))
        except SafetyError as e:
            sys.exit(f"SAFETY STOP: {e}")
    elif cmd == "snap":   # snap [file] [camera: index | URL | name in cameras.json]
        print(snap(argv[2] if len(argv) > 2 and argv[2] != "-" else None, argv[3] if len(argv) > 3 else 0))
    elif cmd == "torque":   # torque on|off  — 'on' first sets goals = current pose (no jump)
        with open_serial() as sp:
            cur = _query(sp, tries=5)
            if argv[2] == "on":
                if cur is None:
                    sys.exit("no feedback; refusing to enable torque")
                hold_here(sp, _query(sp, tries=3) or cur); time.sleep(0.05)
                sp.write(b'{"T":210,"cmd":1}\n'); time.sleep(0.5)
                if os.path.exists(TEACH_FLAG): os.remove(TEACH_FLAG)
            else:
                sp.write(b'{"T":210,"cmd":0}\n'); time.sleep(0.5)
            print(fmt_status(_query(sp, tries=5)))
    elif cmd == "teach":   # teach <name>   e.g. table, screen
        teach(argv[2] if len(argv) > 2 else "table")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv)


# ---- Contact-guarded descent (setup 2): never press into an object that isn't where we expected ----
def guarded_descent(x, y, z_target, a3, step=5.0, dz_stop=4.0, load_stop=120, verbose=False):
    """Descend vertically from the current height to z_target at (x, y) in `step` mm increments.
    Aim correction: the offset between commanded and measured tip at the start is re-applied every step
    (cancels sag without a full closed loop per step). Stops if the measured tip lags the step target by
    > dz_stop for 2 consecutive steps or a joint load (S/E/T) jumps > load_stop over its baseline.
    Returns {"reached": bool, "z": measured z, "reason": str}."""
    import kin
    with open_serial() as s:
        st = _query(s); check_health(st)
        seed_last_cmd(st)
        z = st["z"]; off = [x - st["x"], y - st["y"], 0.0]
        base = {k: st["t" + k] for k in "SET"}; hits = 0; first = True
        while z > z_target + 0.5:
            z = max(z - step, z_target)
            aim = (x + off[0], y + off[1], z + off[2])
            q = kin.ik(*aim, a3); check_joints(q); check_target(*aim)
            _send_joints(s, q); c = _settle(s, timeout=2)
            lag = c["z"] - z; L = {k: c["t" + k] for k in "SET"}
            jump = max(abs(L[k] - base[k]) for k in L)
            if first:
                base = L; first = False
                off[2] = z - c["z"]          # learn the vertical sag offset on the first step
            if verbose: print(f"  z cmd {z:6.1f} meas {c['z']:6.1f} lag {lag:+5.1f} jump {jump}")
            hits = hits + 1 if (lag > dz_stop or jump > load_stop) else 0
            if hits >= 2:
                retreated = False
                for up in (25, 15, 8):                       # checked retreat; smaller steps if needed
                    try:
                        back = kin.ik(x + off[0], y + off[1], c["z"] + up + off[2], a3); check_pose(back)
                        _send_joints(s, back); _settle(s, timeout=2); retreated = True; break
                    except (ValueError, SafetyError):
                        continue
                return {"reached": False, "z": round(c["z"], 1), "retreated": retreated,
                        "reason": f"contact (lag {lag:+.1f} mm, load jump {jump})"}
        c = _settle(s, timeout=2) or _query(s)              # one more settled observation at the target
        lag = c["z"] - z_target
        if lag > dz_stop:
            return {"reached": False, "z": round(c["z"], 1), "reason": f"stopped {lag:+.1f} mm above target (contact)"}
        return {"reached": True, "z": round(c["z"], 1), "reason": "ok"}


def stream_path(poses, dt=0.08, final_closed_loop=True):
    """Smooth execution of a pre-validated Cartesian path [(x,y,z,a3), ...]: IK + check every sample first,
    then stream joint targets over ONE serial session every `dt` s (no per-point settle), and finish with a
    closed-loop move_xyz to the last pose. Raises SafetyError before moving if any sample is unsafe."""
    import kin
    qs = []
    for i, (x, y, z, a3) in enumerate(poses):
        try:
            q = kin.ik(x, y, z, a3)
        except ValueError as e:
            raise SafetyError(f"sample {i}: {e}")
        check_pose(q); qs.append(q)
    with open_serial() as s:
        st = _query(s); check_health(st)
        seed_last_cmd(st)
        for q in qs:
            _send_joints(s, q); time.sleep(dt)
        c = _settle(s, timeout=3); check_health(c)
    if final_closed_loop:
        c = move_xyz(*poses[-1][:3], a3=poses[-1][3], verbose=False)
    return c
