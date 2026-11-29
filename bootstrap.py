"""Hands-free setup / calibration for a new venue.  Runs under WINDOWS Python (COM port + webcams);
GPU detection goes to the WSL perception server (http://127.0.0.1:8770) via scene.py.

    ./bootstrap all                       # connect sensors cameras table cam_calib survey (+ report), new setup folder
    ./bootstrap connect | sensors | cameras | table | cam_calib | survey | report
    ./bootstrap auto_pose "teal mints box" box_spot [--height 20] [--no-touch]
    ./bootstrap plan                      # table probe plan only (no motion)
    flags: --new (start a new setups/<ts>/ folder; `all` implies it)

Every step writes setups/<ts>/<step>.json (+ images/traces) and ACTIVATES its result by copying into the live
locations (setup_active.json, cameras.json, logs/teach_points.json 'table', logs/homography.json,
logs/survey.json). The live files from before a new setup are archived in setups/<ts>/previous_live/.

Contact sensing = the arm's own joint feedback: the measured tip stops following the commanded descent (lag) and/or
the shoulder/elbow/wrist load jumps over a baseline learned on the first step. Thresholds come from the `sensors`
step (idle noise floor) when available. Every probe logs its full per-step trace.
"""
import json, math, os, shutil, sys, time, traceback

HERE = os.path.dirname(os.path.abspath(__file__))
SETUPS = os.path.join(HERE, "setups")
ACTIVE_PTR = os.path.join(SETUPS, "ACTIVE")
SETUP_ACTIVE = os.path.join(HERE, "setup_active.json")
LIVE = {"cameras": os.path.join(HERE, "cameras.json"),
        "teach_points": os.path.join(HERE, "logs", "teach_points.json"),
        "homography": os.path.join(HERE, "logs", "homography.json"),
        "survey": os.path.join(HERE, "logs", "survey.json"),
        "setup_active": SETUP_ACTIVE}

TABLE_PRIOR = (-145.0, -95.0)   # base stands on the table -> table z in the arm frame (setups 1-2: -113...-129)
Z_HOVER = 20.0                  # transit height between probe points (tool pointing down; ~140 mm above the table)
Z_MIN = -150.0                  # never command the tip lower than this while probing
RAISE_MM = 40.0                 # raise after contact for the "raised" calibration frame
SURVEY_Q = ["laptop", "computer monitor", "keyboard", "person", "cup", "cable", "box", "bottle", "phone"]
NAME_Q = ["robot arm", "table", "laptop", "computer monitor", "person"]
DEFAULT_LAG, DEFAULT_LOAD = 4.0, 120.0
HOME_JOINTS = [0.0, 0.0, 1.6, 0.0]   # firmware init pose (b,s,e,t), reached with a checked move
LEGACY_NAMES = ("front", "side", "back")   # agent.py / autoresearch / demo_plan expect these names


# ------------------------------------------------------------------ setup folder + activation
def _j(path, default=None):
    try:
        return json.load(open(path))
    except Exception:
        return default


def _w(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(data, open(path, "w"), indent=1)


def setup_dir(new=False):
    os.makedirs(SETUPS, exist_ok=True)
    cur = open(ACTIVE_PTR).read().strip() if os.path.exists(ACTIVE_PTR) else None
    if cur and not new and os.path.isdir(os.path.join(SETUPS, cur)):
        return os.path.join(SETUPS, cur)
    ts = time.strftime("%Y-%m-%d_%H%M%S")
    d = os.path.join(SETUPS, ts)
    arch = os.path.join(d, "previous_live")
    os.makedirs(arch)
    for k, p in LIVE.items():                    # archive whatever is live now (hand calibration or older setup)
        if os.path.exists(p):
            shutil.copy2(p, os.path.join(arch, os.path.basename(p)))
    open(ACTIVE_PTR, "w").write(ts)
    print(f"[setup] new setup folder {d} (previous live files archived)")
    return d


def activate(src, live_key, merge=None):
    """Copy a setup result into its live location. merge(old_live, new) -> data for merged files."""
    dst = LIVE[live_key]
    if merge:
        _w(dst, merge(_j(dst, {}), _j(src)))
    else:
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(src, dst)
    print(f"[activate] {os.path.relpath(src, HERE)} -> {os.path.relpath(dst, HERE)}")


def posix(p):
    p = str(p).replace("\\", "/")
    return "/home/" + p.split("/home/", 1)[1] if "/home/" in p else p


# ------------------------------------------------------------------ hardware helpers (lazy imports: Windows only)
def R():
    import roarm
    return roarm


def grab(idx, tries=2):
    import cv2
    for _ in range(tries):
        cap = cv2.VideoCapture(int(idx), cv2.CAP_DSHOW)
        if not cap.isOpened():
            continue
        cap.set(3, 1280); cap.set(4, 720)
        ok, f = False, None
        for _ in range(8):
            ok, f = cap.read()
        cap.release()
        if ok and f is not None:
            return f
    return None


def grab_all(cams, folder, tag):
    import cv2
    os.makedirs(folder, exist_ok=True)
    out = {}
    for name, idx in cams.items():
        f = grab(idx)
        if f is not None:
            p = os.path.join(folder, f"{tag}_{name}.jpg"); cv2.imwrite(p, f); out[name] = p
    return out


def set_roll(r):
    R().send({"T": 101, "joint": 5, "rad": round(r, 4), "spd": 0, "acc": 10}, wait=1.2)


def set_grip(g):
    R().send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.8)


def _grip_on(s, g):
    s.write((json.dumps({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, separators=(",", ":")) + "\n").encode())


def go_home():
    """Rise straight up if near the table, then a checked joint move to the home pose."""
    import kin
    rr = R()
    st = rr.status()
    if st["z"] < 30:
        a3 = kin.tool_angle(st["s"], st["e"], st["t"])
        zt = max(st["z"] + 60, 40)
        cands = [a3] + [c for c in (3.1, 3.0, 2.9, 2.8, 2.6) if abs(c - a3) > 0.02]
        best = pick_a3(st["x"], st["y"], zs=(st["z"], (st["z"] + zt) / 2, zt), cands=cands)
        order = ([best] if best else []) + [c for c in cands if c != best]
        for i, c in enumerate(order):     # closed-loop re-aims can push a marginal wrist (t 1.204 > 1.2) over: try the next angle
            try:
                _with_low(lambda: rr.move_xyz(st["x"], st["y"], zt, a3=c, verbose=False), ignore_table=True); break
            except rr.SafetyError:
                if i == len(order) - 1: raise
    rr.move_joints(HOME_JOINTS, verbose=False)        # FK-checked (firmware T:100 bypasses every check)
    set_roll(0.0); set_grip(3.12)
    st = rr.status(); rr.check_health(st)
    return {k: round(st[k], 1) for k in "xyz"}


def _with_low(fn, zmin=Z_MIN, ignore_table=False):
    """Run fn with probing margins: closed-loop moves allowed below the provisional floor (contact-guarded
    callers only), sag pre-check off. Always restores."""
    rr = R()
    saved = (rr.LIMITS["z"], rr.SAG_CHECK, rr.TABLE)
    rr.LIMITS["z"] = (zmin, saved[0][1]); rr.SAG_CHECK = False
    if ignore_table:
        rr.TABLE = None
    try:
        with rr.grasp_mode():
            return fn()
    finally:
        rr.LIMITS["z"], rr.SAG_CHECK, rr.TABLE = saved


def thresholds(d):
    s = _j(os.path.join(d, "sensors.json"), {}) or {}
    th = s.get("thresholds", {})
    return th.get("lag_mm", DEFAULT_LAG), th.get("load_jump", DEFAULT_LOAD)


def pick_a3(x, y, zs=(Z_HOVER, -60, -100, -128), cands=(3.0, 3.1, 2.9, 2.8)):
    import kin
    rr = R()
    m = 0.04                                           # margin: closed-loop re-aims shift joints a little
    for a3 in cands:
        try:
            for z in zs:
                q = kin.ik(x, y, z, a3)
                for k, v in zip("bset", q):
                    lo, hi = rr.JOINT_RANGE[k]
                    if not lo + m <= v <= hi - m:
                        raise ValueError(k)
            return a3
        except Exception:
            pass
    return None


CONTACT_RULES = ("lag", "load", "or", "and")
DEFAULT_RULE = "or"          # overwritten by setups/<ts>/contact_test.json winner when present (see contact_rule())


def contact_hit(rule, lag, jump, lag_th, load_th):
    a, b = lag > lag_th, jump > load_th
    return {"lag": a, "load": b, "or": a or b, "and": a and b}[rule]


def detect_contact(trace, rule, lag_th, load_th, hits_needed=2):
    """Offline: index of the step where `rule` would have declared contact on a recorded trace (or None)."""
    hits = 0
    for i, r in enumerate(trace[1:], 1):
        hits = hits + 1 if contact_hit(rule, r.get("lag_rel", r["lag"] - trace[0]["lag"]), r["jump"], lag_th, load_th) else 0
        if hits >= hits_needed:
            return i
    return None


def contact_rule(d):
    ct = _j(os.path.join(d, "contact_test.json")) or _j(os.path.join(HERE, "logs", "contact_test_best.json")) or {}
    return (ct.get("best") or {}).get("rule", DEFAULT_RULE)


def touch_probe(x, y, a3, z_start, z_min, lag_th, load_th, step_far=8.0, step_near=4.0, near_below=-85.0,
                hits_needed=2, on_contact=None, trace_path=None, rule="or", record_only=False):
    """Contact-guarded vertical descent at (x, y) from the current hover. Contact (rule 'or') = measured tip lags the
    commanded z by > lag_th or an S/E/T load jumps > load_th over the baseline learned on the first step, for
    `hits_needed` consecutive steps ('lag' / 'load' / 'and' selectable). record_only: keep descending until a hard
    guard (relative lag > 10 mm or jump > 250) so every rule can be evaluated offline on the same trace.
    Calls on_contact(feedback) while touching, then backs off immediately to z_start.
    Returns {"contact": bool, "z": contact z, "signature": {...}, "trace": [...]}."""
    import kin
    rr = R()
    trace, res = [], {"contact": False, "z": None}
    with rr.open_serial() as s:
        st = rr._query(s); rr.check_health(st)
        if hasattr(rr, "seed_last_cmd"): rr.seed_last_cmd(st)
        base = {k: st["t" + k] for k in "SET"}
        z, hits, first = z_start, 0, True
        while z > z_min:
            z_next = max(z - (step_far if z > near_below else step_near), z_min)
            try:
                q = kin.ik(x, y, z_next, a3); rr.check_joints(q)
                rr._send_joints(s, q)
            except (ValueError, rr.SafetyError) as e:      # end of safe travel: stop here and back off
                res["limit"] = f"descent stopped at z {z:.0f}: {e}"; break
            z = z_next
            c = rr._settle(s, timeout=2)
            lag = c["z"] - z; L = {k: c["t" + k] for k in "SET"}
            jump = max(abs(L[k] - base[k]) for k in L)
            row = {"z_cmd": round(z, 1), "z_meas": round(c["z"], 1), "lag": round(lag, 1),
                   "loads": L, "jump": jump, "xy_meas": [round(c["x"], 1), round(c["y"], 1)]}
            trace.append(row)
            if first:      # re-baseline on the first step: loads shift once motion starts, and the tip hangs
                base = L; first = False          # ~7 mm BELOW the command from sag -> lag is measured relative to this
                lag0 = lag
                for r0 in trace: r0["jump"] = 0; r0["lag_rel"] = 0.0
                continue
            lag = lag - lag0
            row["lag_rel"] = round(lag, 1)
            if record_only:
                if lag > 10 or jump > 250:
                    res.update(contact=True, z=round(c["z"], 1), xy=row["xy_meas"], signature={"lag_mm": row["lag"], "load_jump": jump, "by": "hard guard"})
                    break
                continue
            hit = contact_hit(rule, lag, jump, lag_th, load_th)
            hits = hits + 1 if hit else 0
            if hits >= hits_needed:
                res.update(contact=True, z=round(c["z"], 1), xy=row["xy_meas"],
                           signature={"lag_mm": row["lag"], "load_jump": jump, "baseline": base, "rule": rule,
                                      "steps": len(trace),
                                      "by": ("lag" if lag > lag_th else "") + ("+load" if jump > load_th else "")})
                if on_contact:
                    try:
                        on_contact(c, s)
                    except Exception as e:
                        res["on_contact_error"] = str(e)
                break
        # back off immediately
        rr._send_joints(s, kin.ik(x, y, z_start, a3)); rr._settle(s, timeout=3)
    res["trace"] = trace
    if trace_path:
        _w(trace_path, {"x": x, "y": y, "a3": a3, "lag_th": lag_th, "load_th": load_th, **res})
    return res


# ------------------------------------------------------------------ 1. connect
def find_port():
    import serial, serial.tools.list_ports
    found = []
    for p in serial.tools.list_ports.comports():
        try:
            s = serial.Serial(); s.port, s.baudrate, s.timeout = p.device, 115200, 0.1
            s.dtr = False; s.rts = False; s.open(); time.sleep(0.2); s.reset_input_buffer()
            buf = b""
            for _ in range(2):
                s.write(b'{"T":105}\n'); end = time.time() + 1.2
                while time.time() < end:
                    buf += s.read(4096)
                if b'{"T":1051' in buf:
                    break
            s.close()
            found.append((p.device, b'{"T":1051' in buf, p.description))
        except Exception as e:
            found.append((p.device, False, f"{p.description} ({e})"))
    return found


def rts_reset(port, listen=12.0):
    import serial
    s = serial.Serial(); s.port, s.baudrate, s.timeout = port, 115200, 0.1
    s.dtr = False; s.rts = False; s.open()
    s.rts = True; time.sleep(0.15); s.rts = False
    end, buf = time.time() + listen, b""
    while time.time() < end:
        buf += s.read(4096)
    s.close()
    return buf.decode(errors="replace")


def _init_failed(st):
    return st["v"] < 100 or abs(st["b"]) > 3.0 or abs(st["s"]) > 2.5


def step_connect(d, a):
    rr = R()
    ports = find_port()
    arm = [p for p, ok, _ in ports if ok]
    out = {"ports": [{"port": p, "arm": ok, "desc": desc} for p, ok, desc in ports]}
    if not arm:
        raise SystemExit(f"no RoArm found on {[p for p, _, _ in ports]} (USB-C on the base, the one marked for data; "
                         "driver CP210x)")
    rr.PORT = arm[0]; out["port"] = arm[0]
    st = rr.status()
    out["v_initial"] = st["v"] / 100
    if st["v"] / 100 < rr.MIN_V:
        _w(os.path.join(d, "connect.json"), out)
        raise SystemExit(f"supply {st['v']/100:.2f} V < {rr.MIN_V} V: switch on the 12 V supply AND the power switch on "
                         "the base, then rerun `./bootstrap connect` (it resets the controller if init failed)")
    if _init_failed(st):
        print("[connect] servos look uninitialised (Init failed at boot) -> RTS reset (arm will home itself)")
        log = rts_reset(arm[0]); out["reset_log_tail"] = log[-600:]; out["reset"] = True
        st = rr.status()
        if _init_failed(st):
            raise SystemExit("still uninitialised after reset; check 12 V + switch, then rerun")
    if not all(st["torswitch" + k] for k in "BSETR"):
        print("[connect] torque off -> re-enable at current pose (no jump)")
        with rr.open_serial() as s:
            cur = rr._query(s, tries=5); rr.hold_here(s, cur); time.sleep(0.3)
            s.write(b'{"T":210,"cmd":1}\n'); time.sleep(0.5)
        st = rr.status(); out["torque_enabled"] = True
    if st["s"] < -1.2:
        print("[connect] arm folded -> firmware home"); rr.send({"T": 100}, wait=6.0); st = rr.status()
    rr.check_health(st)
    out.update(v=st["v"] / 100, xyz=[round(st[k], 1) for k in "xyz"], joints={k: round(st[k], 3) for k in "bsetrg"},
               loads={k: st["t" + k] for k in "BSETRG"}, time=time.strftime("%F %T"))
    p = os.path.join(d, "connect.json"); _w(p, out)
    sa = _j(SETUP_ACTIVE, {}) or {}; sa.update(port=arm[0], setup=os.path.basename(d), updated=time.strftime("%F %T"))
    _w(os.path.join(d, "setup_active.json"), sa); activate(os.path.join(d, "setup_active.json"), "setup_active")
    print(f"[connect] arm on {arm[0]}, {out['v']:.2f} V, tip {out['xyz']}")
    return out


# ------------------------------------------------------------------ 1b. sensors (noise floor)
def _sample(n=15, dt=0.2):
    rr = R()
    rows = []
    with rr.open_serial() as s:
        for _ in range(n):
            st = rr._query(s)
            if st: rows.append(st)
            time.sleep(dt)
    import statistics as S
    out = {}
    for k in ["tB", "tS", "tE", "tT", "tR", "tG", "x", "y", "z"]:
        v = [r[k] for r in rows]
        out[k] = {"mean": round(S.mean(v), 1), "std": round(S.pstdev(v), 2), "range": round(max(v) - min(v), 1)}
    return out


def step_sensors(d, a):
    """Idle joint loads/position noise at a few poses + a few clear-air descent steps -> adaptive thresholds."""
    import kin
    rr = R()
    go_home()
    res = {"poses": {}}
    res["poses"]["home"] = _sample()
    x, y = 200.0, 0.0
    a3 = pick_a3(x, y, zs=(60, 20))
    rr.move_xyz(x, y, 60, a3=a3, verbose=False)
    res["poses"]["down_r200_z60"] = _sample()
    # clear-air descent 60 -> 20 in 8 mm steps: what do lag / load jump look like WITHOUT contact?
    tr = touch_probe(x, y, a3, 60, 20, lag_th=1e9, load_th=1e9, step_far=8, near_below=-1e9,
                     trace_path=os.path.join(d, "traces", "sensors_clear_air.json"))
    lags = [r["lag"] - tr["trace"][0]["lag"] for r in tr["trace"][1:]]; jumps = []
    base = tr["trace"][0]["loads"] if tr["trace"] else {}
    for r in tr["trace"][1:]:
        jumps.append(max(abs(r["loads"][k] - base[k]) for k in base))
    res["clear_air"] = {"lag_max": max(lags, default=0), "jump_max": max(jumps, default=0)}
    load_std = max(res["poses"][p][k]["std"] for p in res["poses"] for k in ("tS", "tE", "tT"))
    lag_th = round(max(DEFAULT_LAG, res["clear_air"]["lag_max"] + 2.5), 1)
    load_th = round(max(60.0, min(200.0, 2.0 * res["clear_air"]["jump_max"] + 6 * load_std + 30)), 0)
    res["thresholds"] = {"lag_mm": lag_th, "load_jump": load_th,
                         "rule": "lag = max(4, clear-air max lag + 2.5); load = clamp(2*clear-air jump + 6*idle std + 30, 60, 200)"}
    res["home"] = go_home()
    _w(os.path.join(d, "sensors.json"), res)
    print(f"[sensors] idle load std <= {load_std}, clear-air lag {res['clear_air']['lag_max']} jump "
          f"{res['clear_air']['jump_max']} -> thresholds lag {lag_th} mm, load {load_th}")
    return res


# ------------------------------------------------------------------ 1c. contact_test: which contact rule / step size
def step_contact_test(d, a):
    """Touch one clear spot 3x at each step size, recording until a hard guard, then score every rule offline:
    repeatability (std of detected z), agreement with the live table plane, early-trigger error vs the surface
    (lowest measured z of the trace) and over-travel (how far the command went below the tip)."""
    import statistics as S
    rr = R()
    xy = [float(v) for v in a[0].split(",")] if a and "," in a[0] else [190.0, 40.0]
    x, y = xy
    reps = 3
    steps = [2.0, 4.0, 6.0]
    lag_th, load_th = thresholds(d)
    a3 = pick_a3(x, y)
    tz = rr.table_z(x, y)
    z_start = (tz if tz is not None else -120.0) + 30.0
    go_home()
    rr.move_xyz(x, y, Z_HOVER, a3=a3, verbose=False)
    traces = []
    for step in steps:
        for k in range(reps):
            def run():
                rr.move_xyz(x, y, z_start, a3=a3, verbose=False)
                t0 = time.time()
                r = touch_probe(x, y, a3, z_start, Z_MIN, lag_th, load_th, step_far=step, step_near=step,
                                record_only=True, trace_path=os.path.join(d, "traces", f"ct_s{step:.0f}_{k}.json"))
                r["secs"] = round(time.time() - t0, 1)
                return r
            r = _with_low(run, ignore_table=True)
            traces.append({"step": step, "rep": k, "trace": r["trace"], "secs": r["secs"]})
            print(f"[contact_test] step {step} rep {k}: guard z {r['z']} ({r['secs']} s)")
    _with_low(lambda: rr.move_xyz(x, y, Z_HOVER, a3=a3, verbose=False))
    _w(os.path.join(d, "contact_traces.json"), {"spot": xy, "a3": a3, "plane_z": tz, "traces": traces})
    out = evaluate_contact(d)
    go_home()
    return out


def evaluate_contact(d, lag_ths=(3.0, 4.0, 6.0), load_ths=(40, 60, 100, 150)):
    """Score every rule x threshold x hits on the recorded contact_test traces (no motion)."""
    import statistics as S
    rec = _j(os.path.join(d, "contact_traces.json"))
    if not rec:
        raise SystemExit("no contact_traces.json in this setup: run contact_test first")
    traces, tz = rec["traces"], rec["plane_z"]
    for t in traces:                            # (older traces: compute relative lag / baseline jump here)
        tr = t["trace"]; b = tr[0]["loads"]; l0 = tr[0]["lag"]
        for r in tr:
            r["lag_rel"] = round(r["lag"] - l0, 1); r["jump"] = max(abs(r["loads"][k] - b[k]) for k in b)
    steps = sorted({t["step"] for t in traces})
    # clear-air noise: steps whose command is still >= 8 mm above the plane (or before the first big load rise)
    ref_z = tz if tz is not None else min(r["z_meas"] for t in traces for r in t["trace"])
    clear = [r for t in traces for r in t["trace"][1:] if r["z_meas"] > ref_z + 6]
    noise_load = max([r["jump"] for r in clear] or [10]); noise_lag = max([abs(r["lag_rel"]) for r in clear] or [1])
    lag_ths = [v for v in lag_ths if v >= 2.5 * noise_lag] or [round(2.5 * noise_lag, 1)]
    load_ths = [v for v in load_ths if v >= 2.5 * noise_load] or [round(2.5 * noise_load)]
    print(f"[contact_eval] clear-air noise: load jump {noise_load}, lag {noise_lag} mm -> candidate lag {lag_ths} load {load_ths}")
    rows = []
    for step in steps:
        T = [t for t in traces if t["step"] == step]
        for rule in CONTACT_RULES:
            for lt in (lag_ths if rule != "load" else (None,)):
                for ld in (load_ths if rule != "lag" else (None,)):
                    for hn in (1, 2):
                        zs, errs, over, presses, ok = [], [], [], [], 0
                        for t in T:
                            # surface onset: first step whose load jump exceeds 3x the clear-air jump (>=30)
                            tr = t["trace"]
                            i = detect_contact(tr, rule, lt if lt is not None else 1e9, ld if ld is not None else 1e9, hn)
                            if i is None: continue
                            ok += 1; r = tr[i]
                            zs.append(r["z_meas"]); over.append(r["z_meas"] - r["z_cmd"]); presses.append(r["jump"])
                            if tz is not None: errs.append(r["z_meas"] - tz)
                        if not zs:
                            rows.append({"step": step, "rule": rule, "lag_th": lt, "load_th": ld, "hits": hn,
                                         "detected": f"0/{len(T)}"}); continue
                        row = {"step": step, "rule": rule, "lag_th": lt, "load_th": ld, "hits": hn,
                               "detected": f"{ok}/{len(T)}", "z_mean": round(S.mean(zs), 1), "z_std": round(S.pstdev(zs), 2),
                               "overtravel_mm": round(S.mean(over), 1), "press_load": round(S.mean(presses)),
                               "secs": round(S.mean(t["secs"] for t in T), 1)}
                        if errs: row["vs_plane_mm"] = round(S.mean(errs), 1)
                        # early trigger = detection while load still ~clear-air (false positive risk)
                        row["early"] = sum(1 for p in presses if p < 25)
                        row["score"] = round(row["z_std"] + 0.5 * abs(row.get("vs_plane_mm", 0)) + 0.02 * row["press_load"]
                                             + 0.05 * row["secs"] + 10 * row["early"] + (100 if ok < len(T) else 0), 2)
                        rows.append(row)
    scored = [r for r in rows if "score" in r]
    best = min(scored, key=lambda r: (r["score"], r["rule"] != "or", -r["hits"])) if scored else None
    # best per rule family for the summary table
    fam = {}
    for r in scored:
        k = (r["rule"], r["step"])
        if k not in fam or r["score"] < fam[k]["score"]: fam[k] = r
    out = {"spot": rec["spot"], "plane_z": tz, "noise": {"load_jump": noise_load, "lag_mm": noise_lag}, "rows": rows, "best": best, "best_per_rule_step": list(fam.values()),
           "score": "z_std + 0.5|mean - live table plane| + 0.02*load at detection (press force) + 0.05*s/touch "
                    "+ 10 per early (load<25) trigger + 100 if any touch missed; lower wins"}
    _w(os.path.join(d, "contact_test.json"), out)
    if best:
        _w(os.path.join(HERE, "logs", "contact_test_best.json"), {"best": best, "from": os.path.basename(d)})
    print(f"{'step':>4} {'rule':>5} {'lag>':>5} {'load>':>5} {'hits':>4} {'det':>5} {'z_mean':>7} {'std':>5} {'plane':>6} {'press':>5} {'s':>5} score")
    for r in sorted(fam.values(), key=lambda r: (r["step"], r["score"])):
        print(f"{r['step']:4.0f} {r['rule']:>5} {str(r['lag_th']):>5} {str(r['load_th']):>5} {r['hits']:4d} {r['detected']:>5} "
              f"{r['z_mean']:>7} {r['z_std']:>5} {r.get('vs_plane_mm', ''):>6} {r['press_load']:>5} {r['secs']:>5} {r['score']}")
    print(f"[contact_eval] best: {best}")
    return out


def step_contact_eval(d, a):
    return evaluate_contact(d)


# ------------------------------------------------------------------ 2. cameras
def _small(img):
    import cv2
    return cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (160, 90)).astype("float32")


def _ncc(a, b):
    import numpy as np
    a = a - a.mean(); b = b - b.mean()
    return float((a * b).sum() / (np.sqrt((a * a).sum() * (b * b).sum()) + 1e-6))


def step_cameras(d, a):
    import cv2, numpy as np
    import scene
    rr = R()
    folder = os.path.join(d, "cams"); os.makedirs(folder, exist_ok=True)
    go_home()
    live = {}
    for i in range(9):
        f = grab(i, tries=1)
        if f is None:
            continue
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        if g.std() < 8:                                # privacy shutter / lock image / black
            print(f"[cameras] {i}: blank (std {g.std():.1f}) - ignored"); continue
        live[i] = f; cv2.imwrite(os.path.join(folder, f"idx{i}.jpg"), f)
    if not live:
        raise SystemExit("no camera delivers frames")
    print(f"[cameras] live indices {sorted(live)}")
    # wrist id: image change when only the wrist roll moves
    st = rr.status(); r0 = st["r"]
    frames = {i: [_small(live[i])] for i in live}
    for dr in (0.5, -0.5):
        set_roll(r0 + dr); time.sleep(0.6)
        for i in live:
            f = grab(i, tries=1)
            if f is not None: frames[i].append(_small(f))
    set_roll(r0)
    change = {i: round(float(np.mean([np.abs(fr - frames[i][0]).mean() for fr in frames[i][1:]])), 2)
              for i in live if len(frames[i]) > 1}
    static = [i for i in change if change[i] < 0.2]     # bit-identical frames = synthetic privacy/lock image
    for i in static:
        print(f"[cameras] {i}: static image (privacy shutter / lock screen) - ignored"); live.pop(i); change.pop(i)
    ranked = sorted(change, key=lambda i: -change[i])
    wrist = ranked[0] if ranked and (len(ranked) == 1 or change[ranked[0]] > 2.0 * change[ranked[1]]) else None
    print(f"[cameras] roll-change per index {change} -> wrist = {wrist}")
    # names for fixed cameras: keep a previous name when the view matches its thumbnail, else cam_a, cam_b, ...
    prev = _j(LIVE["cameras"], {}) or {}
    prev_th = {n: p for n, p in (prev.get("_thumbs") or {}).items() if n != "wrist"}
    prev_imgs = {}
    for n, p in prev_th.items():
        pp = p if os.path.isabs(p) else os.path.join(HERE, p)
        im = cv2.imread(pp)
        if im is not None: prev_imgs[n] = _small(im)
    cams, desc, thumbs, info = {}, {}, {}, {}
    if wrist is not None:
        cams["wrist"] = wrist
        desc["wrist"] = "on the gripper, looks along the tool; useful when the gripper points at the table"
    fixed = [i for i in sorted(live) if i != wrist]
    have_gpu = scene.available()
    forced = {}
    for t in a:                                         # --names front=4,side=2,back=3
        if "=" in t and any(t.startswith(n + "=") for n in LEGACY_NAMES + ("wrist",)):
            forced.update({k: int(v) for k, v in (kv.split("=") for kv in t.split(","))})
    sees_all, match = {}, {}
    for i in fixed:
        sees = {}
        if have_gpu:
            p = os.path.join(folder, f"idx{i}.jpg")
            for q in NAME_Q:
                ds = [x for x in scene.detect(p, [q], score_thr=0.45) if x["label"] == q]
                if ds: sees[q] = round(ds[0]["score"], 2)
        sees_all[i] = sees
        sm = _small(live[i])
        match[i] = sorted(((round(_ncc(sm, im), 2), n) for n, im in prev_imgs.items()), reverse=True)
    names, used = {}, set()
    for n, i in forced.items():
        if i in fixed: names[i] = n; used.add(n)
    # 1) same view as a previous camera (NCC > 0.6, best pairs first) keeps its name
    pairs = sorted(((sc, i, n) for i in fixed for sc, n in match[i] if sc > 0.6), reverse=True)
    for sc, i, n in pairs:
        if i not in names and n not in used: names[i] = n; used.add(n)
    # 2) new views: legacy names in order front, side, back; 'front' goes to the view that sees the arm best
    rest = sorted((i for i in fixed if i not in names), key=lambda i: -sees_all[i].get("robot arm", 0))
    free = [n for n in LEGACY_NAMES if n not in used]
    letters = iter("abcdefgh")
    for i in rest:
        names[i] = free.pop(0) if free else f"cam_{next(letters)}"
    new_view = [i for i in fixed if not any(sc > 0.6 for sc, _ in match[i])]
    if new_view:
        print("[cameras] NEW VIEWS (no match with the previous setup) -> default names: " +
              ", ".join(f"idx {i} = {names[i]}" for i in new_view) +
              "\n          check setups/<ts>/cameras_sheet.jpg; override with: ./bootstrap cameras --names front=4,side=2,back=3")
    for i in fixed:
        name = names[i]
        cams[name] = i
        desc[name] = (f"fixed camera idx {i}; sees " + ", ".join(f"{k} ({v})" for k, v in sees_all[i].items())) if sees_all[i] \
                     else f"fixed camera idx {i}"
        if name in (prev.get("_desc") or {}) and i not in new_view:
            desc[name] = prev["_desc"][name]
        info[name] = {"idx": i, "sees": sees_all[i], "match_prev": match[i][:2], "same_view": i not in new_view}
    for n, i in cams.items():
        thumbs[n] = os.path.relpath(os.path.join(folder, f"idx{i}.jpg"), HERE).replace("\\", "/")
    data = {**cams, "_desc": desc, "_thumbs": thumbs, "_info": info, "_roll_change": change,
            "_setup": os.path.basename(d), "_time": time.strftime("%F %T")}
    p = os.path.join(d, "cameras.json"); _w(p, data); activate(p, "cameras")
    # contact sheet
    tiles = []
    for n, i in cams.items():
        t = cv2.resize(live[i], (480, 270)); cv2.putText(t, f"{n} (idx {i})", (8, 28), 0, 0.8, (0, 0, 255), 2)
        tiles.append(t)
    while len(tiles) % 2: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(os.path.join(d, "cameras_sheet.jpg"),
                np.vstack([np.hstack(tiles[k:k + 2]) for k in range(0, len(tiles), 2)]))
    print(f"[cameras] {json.dumps(cams)}")
    return data


def fixed_cams():
    c = _j(LIVE["cameras"], {}) or {}
    return {k: v for k, v in c.items() if not k.startswith("_") and k != "wrist" and isinstance(v, int)}


# ------------------------------------------------------------------ 3. table (+ contact frames for 4.)
def parse_avoid(a):
    out = []
    for i, t in enumerate(a):
        if t == "--avoid" and i + 1 < len(a):
            for part in a[i + 1].split(";"):
                v = [float(q) for q in part.split(",")]
                out.append((v[0], v[1], v[2] if len(v) > 2 else 70.0))
    return out


def probe_plan(n=12, radii=(165.0, 215.0, 255.0), b_lim=1.25, avoid=()):
    """n points cycling through `radii` (inner ring for the plane near the base, outer ring = the work area the
    cameras must cover), spread over base angles. Points within an --avoid circle are moved to another radius or
    rotated (+-0.15..0.45 rad), else skipped."""
    rr = R()
    pts = []
    for i in range(n):
        b0 = -b_lim + 2 * b_lim * i / (n - 1)
        r0 = radii[i % len(radii)]
        cands = [(b0, r0)] + [(b0, r) for r in radii if r != r0] + \
                [(b0 + s_ * db, r) for db in (0.15, 0.3, 0.45) for s_ in (1, -1) for r in radii]
        chosen = None
        for b, r in cands:
            x, y = r * math.cos(b), r * math.sin(b)
            if all(math.hypot(x - ax, y - ay) >= ar for ax, ay, ar in avoid) and pick_a3(x, y) is not None:
                chosen = (b, r, x, y); break
        if chosen is None:
            pts.append({"x": round(r0 * math.cos(b0), 1), "y": round(r0 * math.sin(b0), 1), "b": round(b0, 3), "r": r0,
                        "a3": None, "skip": "inside an --avoid zone / no feasible tool angle"}); continue
        b, r, x, y = chosen
        a3 = pick_a3(x, y)
        note = None
        try:
            rr.check_target(x, y, Z_HOVER)
        except Exception as e:
            note = f"unsafe hover: {e}"
        pts.append({"x": round(x, 1), "y": round(y, 1), "b": round(b, 3), "r": r, "a3": a3, "skip": note})
    return pts


def _wrist_clear(x, y, a3, folder, tag):
    """At the hover above (x,y): does the wrist cam see an object right under the tool? (advisory)"""
    import scene
    w = (_j(LIVE["cameras"], {}) or {}).get("wrist")
    if w is None or not scene.available():
        return True, "no wrist cam / GPU"
    import cv2
    f = grab(w)
    if f is None:
        return True, "wrist frame failed"
    p = os.path.join(folder, f"{tag}_wrist.jpg"); cv2.imwrite(p, f)
    H, W = f.shape[:2]
    for q in ["box", "cup", "bottle", "laptop", "phone"]:    # not "keyboard": the cutting-mat grid triggers it
        for dt in scene.detect(p, [q], score_thr=0.5):
            x0, y0, x1, y1 = dt["bbox_xyxy"]
            if (x1 - x0) * (y1 - y0) > 0.25 * W * H:
                continue                          # big boxes = mat corners / table edges seen up close (false alarms)
            if x0 < W * 0.5 < x1 and y0 < H * 0.5 < y1:
                return False, f"{q} ({dt['score']:.2f}) under the tool in the wrist view"
    return True, "clear"


def touch_points(d, pts, capture=True, tag="table"):
    """Hover -> contact-guarded descent -> (capture contact + raised frames) -> back off, for each point."""
    import kin
    rr = R()
    lag_th, load_th = thresholds(d)
    best = ((_j(os.path.join(d, "contact_test.json")) or _j(os.path.join(HERE, "logs", "contact_test_best.json")) or {})
            .get("best") or {})
    rule, step_near, hits_needed = best.get("rule", DEFAULT_RULE), best.get("step", 4.0), best.get("hits", 2)
    lag_th = best.get("lag_th") or lag_th; load_th = best.get("load_th") or load_th
    print(f"[{tag}] contact rule {rule}, near step {step_near} mm, hits {hits_needed}, lag>{lag_th} mm, load>{load_th}")
    cams = fixed_cams() if capture else {}
    framedir = os.path.join(d, "frames"); os.makedirs(framedir, exist_ok=True)
    results = []
    for k, p in enumerate(pts):
        if p.get("skip"):
            results.append({**p, "status": "skipped", "reason": p["skip"]}); continue
        x, y, a3 = p["x"], p["y"], p["a3"]
        print(f"[{tag}] point {k}: ({x:.0f},{y:.0f}) a3 {a3}")
        try:
            rr.move_xyz(x, y, Z_HOVER, a3=a3, verbose=False)
        except Exception as e:
            results.append({**p, "status": "skipped", "reason": f"hover move refused: {e}"}); continue
        try:
            ok, why = _wrist_clear(x, y, a3, framedir, f"{tag}{k}")
        except Exception as e:
            ok, why = True, f"wrist check failed ({e})"
        p["wrist_check"] = why
        if not ok:
            results.append({**p, "status": "skipped", "reason": why}); print(f"   skip: {why}"); continue
        shots = {}

        def on_contact(c, s, k=k):                   # s = the probe's open serial port (COM can't be opened twice)
            if cams:
                shots["contact"] = grab_all(cams, framedir, f"{tag}{k}_contact")
                g0 = c["g"]
                _grip_on(s, 2.2); time.sleep(0.6)       # open at contact: moving jaw arcs up/away from the table
                shots["open"] = grab_all(cams, framedir, f"{tag}{k}_open")
                _grip_on(s, g0); time.sleep(0.6)
                q = kin.ik(c["x"], c["y"], c["z"] + RAISE_MM, a3)
                rr._send_joints(s, q); shots["raised_fb"] = rr._settle(s, timeout=3)
                shots["raised"] = grab_all(cams, framedir, f"{tag}{k}_raised")

        res = _with_low(lambda: touch_probe(x, y, a3, Z_HOVER, Z_MIN, lag_th, load_th, on_contact=on_contact,
                                            rule=rule, step_near=step_near, hits_needed=hits_needed,
                                            trace_path=os.path.join(d, "traces", f"{tag}{k}.json")), ignore_table=True)
        row = {**p, "trace_file": f"traces/{tag}{k}.json", "steps": len(res["trace"])}
        if not res["contact"]:
            row.update(status="no_contact", reason=f"no contact down to z {Z_MIN} (table edge?)")
        elif not TABLE_PRIOR[0] <= res["z"] <= TABLE_PRIOR[1]:
            row.update(status="object", z=res["z"], signature=res["signature"],
                       reason=f"contact at z {res['z']} outside the table prior {TABLE_PRIOR}: object/obstacle")
        else:
            row.update(status="contact", z=res["z"], xy=res["xy"], signature=res["signature"])
            if shots.get("contact"):
                rf = shots.get("raised_fb") or {}
                rel = lambda v: os.path.relpath(v, d).replace("\\", "/")
                row["frames"] = {"contact": {n: rel(v) for n, v in shots["contact"].items()},
                                 "open": {n: rel(v) for n, v in shots.get("open", {}).items()},
                                 "raised": {n: rel(v) for n, v in shots.get("raised", {}).items()},
                                 "raised_xyz": [round(rf.get(q, 0), 1) for q in "xyz"]}
        print(f"   {row['status']}: z {row.get('z')} {row.get('signature', '')}")
        results.append(row)
    return results


def step_table(d, a):
    import numpy as np
    rr = R()
    if "--refit" in a:                       # re-fit the stored contacts, no motion
        res = _j(os.path.join(d, "table.json"))["points"]
    else:
        go_home()
        plan = probe_plan(avoid=parse_avoid(a))
        res = touch_points(d, plan, capture=True)
    good = [r for r in res if r["status"] == "contact"]
    out = {"points": res, "time": time.strftime("%F %T"), "thresholds": dict(zip(("lag_mm", "load_jump"), thresholds(d)))}
    if len(good) >= 3:
        P = [[r["xy"][0], r["xy"][1], r["z"]] for r in good]
        pl = rr.fit_plane(P)
        # drop one gross outlier (> 6 mm) and refit
        c, n = np.array(pl["point"]), np.array(pl["normal"])
        resid = [abs(float((np.array(p) - c) @ n)) for p in P]
        if max(resid) > 6 and len(P) >= 5:
            j = int(np.argmax(resid)); out["dropped_outlier"] = P[j]; P.pop(j); pl = rr.fit_plane(P)
        c, n = np.array(pl["point"]), np.array(pl["normal"])
        out["rms_mm"] = round(float(np.sqrt(np.mean([((np.array(p) - c) @ n) ** 2 for p in P]))), 2)
        if len(P) >= 6:                     # plane + radial term (arm-frame cone from FK/shoulder-zero error)
            A = np.array([[p[0], p[1], 1.0, math.hypot(p[0], p[1])] for p in P]); zz = np.array([p[2] for p in P])
            coef, *_ = np.linalg.lstsq(A, zz, rcond=None)
            rr_rms = float(np.sqrt(np.mean((A @ coef - zz) ** 2)))
            out["radial_fit"] = {"coef": [round(float(v), 5) for v in coef], "rms_mm": round(rr_rms, 2),
                                 "k_mm_per_100mm": round(float(coef[3]) * 100, 2)}
            if rr_rms < 0.7 * out["rms_mm"]:
                pl["radial_model"] = {"coef": [float(v) for v in coef], "rms_mm": round(rr_rms, 2),
                                      "note": "z = a x + b y + c + k hypot(x,y); used by roarm.table_z"}
                out["model"] = "plane+radial"
            else:
                out["model"] = "plane"
        out["plane"] = pl
        tp = {"points": P, "plane": pl, "time": out["time"], "source": f"bootstrap touch probe {os.path.basename(d)}"}
        _w(os.path.join(d, "teach_points_table.json"), tp)
        old = _j(LIVE["teach_points"], {}) or {}
        if "table" in old:
            out["vs_previous"] = {f"({x:.0f},{y:.0f})": round(_plane_z(pl, x, y) - _plane_z(old["table"]["plane"], x, y), 1)
                                  for x, y in [(150, 0), (250, 0), (200, -150), (200, 150)]}

        def merge(old, new):
            old = dict(old); old["table"] = new; return old
        activate(os.path.join(d, "teach_points_table.json"), "teach_points", merge=merge)
        rr.TABLE = (pl["point"], pl["normal"]); rr.TABLE_MODEL = (pl.get("radial_model") or {}).get("coef")
    else:
        out["error"] = f"only {len(good)} table contacts; plane not updated"
    _w(os.path.join(d, "table.json"), out)
    if "--refit" not in a:
        out["home"] = go_home()
    _w(os.path.join(d, "table.json"), out)
    print(f"[table] {len(good)}/{len(res)} contacts, plane {out.get('plane')}, rms {out.get('rms_mm')}")
    return out


def _plane_z(pl, x, y):
    if pl.get("radial_model"):
        a, b, c, k = pl["radial_model"]["coef"]
        return a * x + b * y + c + k * math.hypot(x, y)
    (cx, cy, cz), (nx, ny, nz) = pl["point"], pl["normal"]
    return cz - (nx * (x - cx) + ny * (y - cy)) / nz


# ------------------------------------------------------------------ 4. camera homographies
TIP_METHODS = ("raise", "openclose", "joint", "detector", "consensus")
CONSENSUS_PX = 25.0


def _diff_mask(img_a, img_b, thr=30):
    import cv2, numpy as np
    A = cv2.GaussianBlur(cv2.cvtColor(img_a, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    B = cv2.GaussianBlur(cv2.cvtColor(img_b, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    m = (cv2.absdiff(A, B) > thr).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))


def _lowest_of_largest(m, min_area=300):
    import cv2, numpy as np
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    comps = [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= min_area]
    if not comps:
        return None
    Hh, Ww = m.shape[:2]
    for big in sorted(comps, key=lambda i: -st[i, cv2.CC_STAT_AREA])[:3]:
        ys, xs = np.where(lab == big)
        vmax = ys.max(); sel = ys >= vmax - 4; u = float(xs[sel].mean())
        if vmax >= Hh - 4 or u <= 3 or u >= Ww - 4:
            continue                       # lowest point on the image border: tip out of view (or cable/shadow)
        return u, float(vmax), {"area": int(st[big, cv2.CC_STAT_AREA]), "n_comps": len(comps)}
    return None


def tip_joint(contact_path, open_path, raised_path, thr=30):
    """Pixels that change BOTH when the jaw opens and when the arm rises (= the gripper at contact), lowest point.
    Rejects scene motion (people, cables, exposure) that shows up in only one of the two differences."""
    import cv2, numpy as np
    C, O, Rr = (cv2.imread(p) if p else None for p in (contact_path, open_path, raised_path))
    if C is None or O is None or Rr is None:
        return None
    def dm(a, b):
        A = cv2.GaussianBlur(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), (7, 7), 0)
        B = cv2.GaussianBlur(cv2.cvtColor(b, cv2.COLOR_BGR2GRAY), (7, 7), 0)
        return cv2.morphologyEx((cv2.absdiff(A, B) > thr).astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    J = cv2.bitwise_and(dm(C, O), cv2.dilate(dm(C, Rr), np.ones((25, 25), np.uint8)))
    J = cv2.morphologyEx(J, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return _lowest_of_largest(J, min_area=80)


def tip_px(method, contact_path, other_path=None):
    """Tip pixel of the touching gripper in one fixed camera.
    raise:     lowest point of |contact - raised 40 mm| (the raised gripper sits higher in the image)
    openclose: lowest point of |closed - opened| at contact (only the moving jaw changes; no arm motion)
    detector:  bottom-centre of the GPU 'robot gripper' box in the contact frame"""
    import cv2
    if method == "detector":
        import scene
        try:
            ds = [x for x in scene.detect(posix(contact_path), ["robot gripper"], score_thr=0.25) if x["label"] == "robot gripper"]
        except Exception:
            return None
        if not ds:
            return None
        x0, y0, x1, y1 = ds[0]["bbox_xyxy"]
        return (x0 + x1) / 2, y1, {"score": round(ds[0]["score"], 2)}
    if not other_path:
        return None
    A, B = cv2.imread(contact_path), cv2.imread(other_path)
    if A is None or B is None:
        return None
    return _lowest_of_largest(_diff_mask(A, B))


def fit_h(xy, uv):
    import cv2, numpy as np
    src = np.array(xy, float); dst = np.array(uv, float)
    if len(src) < 4:
        return None
    H, mask = (cv2.findHomography(src, dst, cv2.RANSAC, 12.0) if len(src) >= 6 else cv2.findHomography(src, dst, 0))
    if H is None:
        return None
    inl = mask.ravel().astype(bool) if mask is not None else np.ones(len(src), bool)
    if inl.sum() >= 4:
        H2, _ = cv2.findHomography(src[inl], dst[inl], 0)
        H = H2 if H2 is not None else H
    pred = cv2.perspectiveTransform(src[:, None, :], H)[:, 0]
    err = np.linalg.norm(pred - dst, axis=1)
    back = cv2.perspectiveTransform(dst[:, None, :], np.linalg.inv(H))[:, 0]
    err_mm = np.linalg.norm(back - src, axis=1)
    rms = float(np.sqrt((err[inl] ** 2).mean()))
    loo = []                                   # leave-one-out: predict each inlier from a fit to the others (mm)
    idx = np.where(inl)[0]
    if len(idx) >= 6:
        for j in idx:
            o = [k for k in idx if k != j]
            Hj, _ = cv2.findHomography(src[o], dst[o], 0)
            if Hj is not None:
                bj = cv2.perspectiveTransform(dst[j][None, None, :], np.linalg.inv(Hj))[0, 0]
                loo.append(float(np.linalg.norm(bj - src[j])))
    return {"H_table_to_px": H.tolist(), "inliers": int(inl.sum()), "n": len(src), "rms_px": round(rms, 1),
            "loo_mm": round(float(np.sqrt(np.mean(np.square(loo)))), 1) if loo else None,
            "err_px": np.round(err, 1).tolist(), "rms_mm": round(float(np.sqrt((err_mm[inl] ** 2).mean())), 1),
            "accepted": bool(inl.sum() >= 5 and rms < 20 and (not loo or np.sqrt(np.mean(np.square(loo))) < 40))}


def best_tip_method():
    b = _j(os.path.join(HERE, "logs", "calib_method_best.json")) or {}
    return b.get("tip_method", "raise")


def project_detection(H, bbox, depth=None):
    """bbox bottom-centre -> table xy; with depth: shift half the object depth away from the camera."""
    import numpy as np
    x0, y0, x1, y1 = bbox
    u, v = (x0 + x1) / 2, y1
    foot = np.array(px_to_table(H, u, v))
    if not depth:
        return foot.tolist()
    away = np.array(px_to_table(H, u, v - 15)) - foot
    away = away / (np.linalg.norm(away) + 1e-9)
    return (foot + 0.5 * depth * away).round(1).tolist()


def step_cam_calib(d, a):
    """Tip pixels at every table contact by all three methods -> per-camera, per-method homographies.
    Scored by reprojection error and (when --ref "OBJECT@x,y" is given) by locating that object."""
    import cv2, numpy as np
    import scene
    tab = _j(os.path.join(d, "table.json"))
    if not tab:
        raise SystemExit("run `table` first (it records the contact frames)")
    pts = [p for p in tab["points"] if p["status"] == "contact"]
    if not any(p.get("frames") for p in pts):                    # no frames recorded: re-touch the contact points
        print("[cam_calib] no contact frames in this setup: re-touching the table points")
        go_home()
        pts = [p for p in touch_points(d, [{**{k: p[k] for k in ("x", "y", "b", "r", "a3")}, "skip": None}
                                           for p in pts], capture=True, tag="calib") if p["status"] == "contact"]
        go_home()
    ref = None
    if "--ref" in a:
        o, xy = a[a.index("--ref") + 1].rsplit("@", 1); ref = (o, [float(v) for v in xy.split(",")])
    force = a[a.index("--tip") + 1] if "--tip" in a else None
    cams = fixed_cams()
    vis_dir = os.path.join(d, "calib_vis"); os.makedirs(vis_dir, exist_ok=True)
    out = {"cameras": {}, "methods": {}, "time": time.strftime("%F %T")}
    per = {}                     # per[name][method] = fit
    for name, idx in cams.items():
        rows = []; vis = None
        for p in pts:
            fr = p.get("frames") or {}
            cp = fr.get("contact", {}).get(name)
            if not cp:
                continue
            cp = os.path.join(d, cp)
            rp = fr.get("raised", {}).get(name); op = fr.get("open", {}).get(name)
            row = {"xy": p["xy"], "z": p["z"]}
            for m, other in (("raise", rp and os.path.join(d, rp)), ("openclose", op and os.path.join(d, op)), ("detector", None)):
                t = tip_px(m, cp, other)
                row[m] = None if t is None else [round(t[0], 1), round(t[1], 1)]
            t = tip_joint(cp, op and os.path.join(d, op), rp and os.path.join(d, rp))
            row["joint"] = None if t is None else [round(t[0], 1), round(t[1], 1)]
            # consensus: the two independent difference methods agree -> trust their mean
            if row["raise"] and row["openclose"] and math.dist(row["raise"], row["openclose"]) <= CONSENSUS_PX:
                row["consensus"] = [round((row["raise"][i] + row["openclose"][i]) / 2, 1) for i in (0, 1)]
            else:
                row["consensus"] = None
            rows.append(row)
            if vis is None: vis = cv2.imread(cp)
            for m, col in (("raise", (0, 0, 255)), ("openclose", (255, 0, 0)), ("detector", (0, 255, 0)), ("joint", (0, 255, 255))):
                if row[m]: cv2.circle(vis, (int(row[m][0]), int(row[m][1])), 6, col, 2)
        if vis is not None:
            cv2.putText(vis, "red=raise blue=open/close green=detector yellow=joint", (10, 30), 0, 0.8, (255, 255, 255), 2)
            cv2.imwrite(os.path.join(vis_dir, f"{name}.jpg"), vis)
        per[name] = {}
        for m in TIP_METHODS:
            use = [r for r in rows if r[m]]
            f = fit_h([r["xy"] for r in use], [r[m] for r in use]) if len(use) >= 4 else None
            per[name][m] = f or {"accepted": False, "n": len(use)}
        # agreement between methods (px) at the same contact
        agree = {}
        for m1, m2 in (("raise", "openclose"), ("raise", "detector"), ("openclose", "detector")):
            dd = [math.dist(r[m1], r[m2]) for r in rows if r[m1] and r[m2]]
            if dd: agree[f"{m1}-{m2}"] = round(float(np.median(dd)), 1)
        out["cameras"][name] = {"idx": idx, "points": rows, "fits": per[name], "method_agreement_px_median": agree}
        print(f"[cam_calib] {name} (idx {idx}): " + "; ".join(
            f"{m} n={per[name][m].get('n')} inl={per[name][m].get('inliers')} rms={per[name][m].get('rms_px')}px/"
            f"{per[name][m].get('rms_mm')}mm" for m in TIP_METHODS) + f"  agree {agree}")
    # reference object: locate with every method, per camera and fused
    if ref:
        shots = grab_all(cams, os.path.join(d, "ref"), "ref")
        dets = {}
        for name, p in shots.items():
            ds = [x for x in scene.detect(posix(p), [ref[0]], score_thr=0.4) if x["label"] == ref[0]]
            if ds: dets[name] = ds[0]["bbox_xyxy"]
        out["ref"] = {"object": ref[0], "xy": ref[1], "detections": dets}
    for m in TIP_METHODS:
        acc = {n: per[n][m] for n in cams if per[n][m].get("accepted")}
        rec = {"cameras": list(acc), "mean_rms_mm": round(float(np.mean([f["rms_mm"] for f in acc.values()])), 1) if acc else None,
               "mean_rms_px": round(float(np.mean([f["rms_px"] for f in acc.values()])), 1) if acc else None}
        if ref and acc:
            locs = {}
            for depth_mode in ("bottom", "depth30"):
                pc = {}
                for n, f in acc.items():
                    if n in out["ref"]["detections"]:
                        pc[n] = project_detection(f["H_table_to_px"], out["ref"]["detections"][n], 30 if depth_mode == "depth30" else None)
                errs = {n: round(math.dist(v, ref[1]), 1) for n, v in pc.items()}
                if pc:
                    w = np.array([1 / max(acc[n]["rms_mm"], 3) ** 2 for n in pc])
                    fused = (np.array(list(pc.values())) * w[:, None]).sum(0) / w.sum()
                    locs[depth_mode] = {"per_camera_xy": pc, "per_camera_err_mm": errs,
                                        "fused_xy": fused.round(1).tolist(), "fused_err_mm": round(math.dist(fused, ref[1]), 1),
                                        "best_single_err_mm": min(errs.values())}
            rec["locate"] = locs
        rec["score"] = None if not acc else round((rec["mean_rms_mm"] or 50) + (
            min(v["fused_err_mm"] for v in rec["locate"].values()) if rec.get("locate") else 0) - 5 * len(acc), 1)
        out["methods"][m] = rec
    scored = {m: r for m, r in out["methods"].items() if r["score"] is not None}
    winner = force or (min(scored, key=lambda m: scored[m]["score"]) if scored else None)
    out["winner"] = winner
    out["score_rule"] = "mean rms_mm (accepted cams) + fused ref error (best depth mode) - 5 mm per accepted camera; lower wins"
    if scored and not force:
        best_loc = None
        r = out["methods"][winner]
        if r.get("locate"):
            dm = min(r["locate"], key=lambda k: r["locate"][k]["fused_err_mm"])
            single = min(r["locate"][dm]["per_camera_err_mm"].items(), key=lambda kv: kv[1])
            best_loc = {"depth_mode": dm, "fused_err_mm": r["locate"][dm]["fused_err_mm"], "best_single": single,
                        "locate_mode": "fused" if r["locate"][dm]["fused_err_mm"] <= single[1] + 3 else f"single:{single[0]}"}
        _w(os.path.join(HERE, "logs", "calib_method_best.json"), {"tip_method": winner, "locate": best_loc,
                                                                  "from": os.path.basename(d), "time": out["time"]})
        out["locate_best"] = best_loc
    # compare with the previous (hand) homographies
    prev = _j(LIVE["homography"], {}) or {}
    hom, choice = {}, {}
    for n, idx in cams.items():                 # per camera: the method that locates the reference best, else
        acc = {m: f for m, f in per[n].items() if f.get("accepted")}     # lowest leave-one-out / rms error
        if not acc:
            continue
        if force and force in acc:
            m = force
        elif ref and n in out["ref"]["detections"]:
            m = min(acc, key=lambda m: math.dist(project_detection(acc[m]["H_table_to_px"], out["ref"]["detections"][n]), ref[1]))
        else:
            m = min(acc, key=lambda m: (acc[m].get("loo_mm") or 99) + acc[m]["rms_mm"] - acc[m]["inliers"])
        f = acc[m]; choice[n] = m
        if ref and n in out["ref"]["detections"]:
            e = math.dist(project_detection(f["H_table_to_px"], out["ref"]["detections"][n]), ref[1])
            if e > 50:
                choice[n] = f"{m} rejected: reference off by {e:.0f} mm"; continue
        hom[str(idx)] = {"H_table_to_px": f["H_table_to_px"], "name": n, "rms_px": f["rms_px"],
                         "rms_mm": max(f["rms_mm"], f.get("loo_mm") or 0),
                         "loo_mm": f.get("loo_mm"), "inliers": f["inliers"], "tip_method": m, "setup": os.path.basename(d)}
    out["per_camera_method"] = choice
    print(f"[cam_calib] per-camera method: {choice}")
    for key, h in hom.items():
        if key in prev:
            Hp = np.array(prev[key]["H_table_to_px"]); Hn = np.array(h["H_table_to_px"])
            grid = np.array([[x, y] for x in (130, 170, 210, 250) for y in (-150, -75, 0, 75, 150)], float)
            pp = cv2.perspectiveTransform(grid[:, None, :], Hp)[:, 0]
            back = cv2.perspectiveTransform(pp[:, None, :], np.linalg.inv(Hn))[:, 0]
            dd = np.linalg.norm(back - grid, axis=1)
            out.setdefault("vs_previous", {})[key] = {"mean_mm": round(float(dd.mean()), 1), "max_mm": round(float(dd.max()), 1),
                                                      "note": "same pixel -> table xy, previous vs new H, x130-250, y+-150"}
    _w(os.path.join(d, "cam_calib.json"), out)
    print(f"[cam_calib] methods: " + json.dumps({m: {k: r.get(k) for k in ('mean_rms_mm', 'score')} for m, r in out['methods'].items()}))
    if out.get("ref"):
        for m, r in out["methods"].items():
            for dm, l in (r.get("locate") or {}).items():
                print(f"   ref {m:9s} {dm:7s} fused {l['fused_xy']} err {l['fused_err_mm']} mm  per-cam {l['per_camera_err_mm']}")
    print(f"[cam_calib] winner tip method: {winner}; vs previous H: {out.get('vs_previous')}")
    # merge per camera: a previous entry survives if that camera still has the SAME view (cameras.json same_view)
    # and the new fit is missing or not better; a changed view (new venue) invalidates the old entry.
    caminfo = (_j(LIVE["cameras"], {}) or {}).get("_info") or {}
    merged, decisions = {}, {}
    for n, idx in cams.items():
        key = str(idx); new = hom.get(key); old = prev.get(key)
        same = (caminfo.get(n) or {}).get("same_view", False)
        old_rms = (old or {}).get("rms_px", 10.0)          # hand-built entries have no rms (≈10 px when fitted)
        better = new is not None and new["rms_px"] <= old_rms
        if ref and new and old and same and n in out["ref"]["detections"]:      # the reference object decides
            bb = out["ref"]["detections"][n]
            e_new = math.dist(project_detection(new["H_table_to_px"], bb), ref[1])
            e_old = math.dist(project_detection(old["H_table_to_px"], bb), ref[1])
            better = e_new <= e_old
            out.setdefault("ref_old_vs_new_mm", {})[n] = {"old": round(e_old, 1), "new": round(e_new, 1)}
        if new and (not old or not same or better):
            merged[key] = new; decisions[n] = f"new ({new['rms_px']} px)"
        elif old and same:
            merged[key] = old; decisions[n] = f"kept previous ({old_rms} px)" + ("" if not new else f"; new was {new['rms_px']} px")
        else:
            decisions[n] = "none (no accepted fit" + ("; previous entry belongs to a different view)" if old else ")")
    out["homography_decisions"] = decisions
    _w(os.path.join(d, "cam_calib.json"), out)
    print(f"[cam_calib] homography per camera: {decisions}")
    if merged:
        _w(os.path.join(d, "homography.json"), merged); activate(os.path.join(d, "homography.json"), "homography")
    elif not merged:
        print("[cam_calib] no camera calibrated - live homography left unchanged")
    return out


# ------------------------------------------------------------------ 5. survey
def px_to_table(H, u, v):
    import numpy as np, cv2
    p = cv2.perspectiveTransform(np.array([[[u, v]]], float), np.linalg.inv(np.array(H)))[0, 0]
    return [round(float(p[0]), 1), round(float(p[1]), 1)]


def step_survey(d, a):
    import cv2, kin
    import scene
    rr = R()
    if not scene.available():
        raise SystemExit("perception server down: start `perception/.venv/bin/python perception/server.py &` in WSL")
    folder = os.path.join(d, "survey"); os.makedirs(folder, exist_ok=True)
    cams = _j(LIVE["cameras"], {}) or {}
    hom = _j(LIVE["homography"], {}) or {}
    items, warnings = [], []
    go_home()
    # fixed cameras (with table positions where calibrated)
    for name, idx in fixed_cams().items():
        f = grab(idx)
        if f is None: continue
        p = os.path.join(folder, f"{name}.jpg"); cv2.imwrite(p, f)
        H = (hom.get(str(idx)) or {}).get("H_table_to_px")
        for q in SURVEY_Q:
            for dt in [x for x in scene.detect(p, [q], score_thr=0.35) if x["label"] == q][:3]:
                x0, y0, x1, y1 = dt["bbox_xyxy"]
                if (x1 - x0) * (y1 - y0) > 0.5 * f.shape[0] * f.shape[1]: continue
                it = {"label": q, "score": round(dt["score"], 2), "camera": name, "bbox_px": [round(v) for v in dt["bbox_xyxy"]]}
                if H:
                    xy = px_to_table(H, (x0 + x1) / 2, y1)
                    if -100 < xy[0] < 700 and -700 < xy[1] < 700:
                        it["table_xy_mm"] = xy; it["radius_mm"] = round(math.hypot(*xy))
                    else:
                        it["table_xy_mm"] = None; it["note"] = "off the table plane / far"
                items.append(it)
    # wrist look-around at a safe height (look-down pose, tip z ~57)
    w = cams.get("wrist")
    if w is not None:
        for b in [-1.2, -0.8, -0.4, 0.0, 0.4, 0.8, 1.2]:
            q = [b, -0.1, 1.75, 1.2]
            try:
                rr.move_joints(q, verbose=False)
            except Exception as e:
                warnings.append(f"wrist survey pose b={b} refused: {e}"); continue
            f = grab(w)
            if f is None: continue
            p = os.path.join(folder, f"wrist_b{b:+.1f}.jpg"); cv2.imwrite(p, f)
            x, y, z = kin.fk(*q); a3 = kin.tool_angle(*q[1:])
            tz = rr.table_z(x, y) or -120.0
            reach = (z - tz) * math.tan(math.pi - a3) if a3 < math.pi else 0.0   # tool axis meets the table here
            gx, gy = x + reach * math.cos(b), y + reach * math.sin(b)
            for qq in SURVEY_Q:
                for dt in [t for t in scene.detect(p, [qq], score_thr=0.35) if t["label"] == qq][:2]:
                    x0, y0, x1, y1 = dt["bbox_xyxy"]
                    if (x1 - x0) * (y1 - y0) > 0.6 * f.shape[0] * f.shape[1]: continue
                    items.append({"label": qq, "score": round(dt["score"], 2), "camera": "wrist", "base_angle": b,
                                  "rough_xy_mm": [round(gx), round(gy)],
                                  "note": "wrist bearing only: object is roughly along this base angle, ±80 mm"})
    # warnings: confident detections only; the cutting-mat grid fakes keyboard/cable/phone in close wrist views
    kept = []
    for it in sorted(items, key=lambda t: -t["score"]):
        wrist = it["camera"] == "wrist"
        if it["score"] < (0.55 if wrist else 0.45) or (wrist and it["label"] in ("keyboard", "cable", "phone")):
            continue
        xy = it.get("table_xy_mm") or it.get("rough_xy_mm")
        if it["label"] != "person" and xy and any(k["label"] == it["label"] and k.get("_xy") and
                                                  math.dist(k["_xy"], xy) < 60 for k in kept):
            continue                                       # same object seen again
        kept.append({**it, "_xy": xy})
    for it in kept:
        xy = it["_xy"]
        if it["label"] == "person":
            warnings.append(f"person visible in {it['camera']} - keep clear during motion")
        elif xy and math.hypot(*xy) < 380:
            warnings.append(f"{it['label']} ({it['score']}) at ~({xy[0]:.0f},{xy[1]:.0f}) mm via {it['camera']}"
                            f"{' (bearing only, +-80 mm)' if it['camera'] == 'wrist' else ''}: inside reach (r<380) - "
                            "consider a keep-out (./arm teach <name>)")
    warnings = sorted(set(warnings))
    out = {"time": time.strftime("%F %T"), "items": items, "warnings": warnings,
           "note": "report only - no keep-out planes were added"}
    out["home"] = go_home()
    p = os.path.join(d, "survey.json"); _w(p, out); activate(p, "survey")
    print(f"[survey] {len(items)} detections, {len(warnings)} warnings")
    for wl in warnings: print("   !", wl)
    return out


# ------------------------------------------------------------------ 6. auto_pose
def roll_for_axis(base, long_axis_rad):
    """Wrist roll so the jaws close ACROSS the object's narrow side (pointing down).
    NOTES: jaw closing direction (world, from +x) = pi/2 + b - r  (roll 0 @ b~0 -> along y; roll -1.5 -> along x;
    setup-1 b -0.47/r -0.47 -> along y). Closing should be perpendicular to the long axis."""
    close_dir = long_axis_rad + math.pi / 2
    r = math.pi / 2 + base - close_dir                 # = base - long_axis
    while r > math.pi / 2: r -= math.pi                # jaw symmetry mod pi: keep |r| <= pi/2 (closest to level)
    while r < -math.pi / 2: r += math.pi
    return r


def locate_multi(obj, folder, want_mask=True):
    """Detect obj in every calibrated fixed camera, project to the table; returns per-camera + fused estimate."""
    import cv2, numpy as np
    import scene
    hom = _j(LIVE["homography"], {}) or {}
    per = []
    for name, idx in fixed_cams().items():
        h = hom.get(str(idx))
        if not h: continue
        f = grab(idx)
        if f is None: continue
        p = os.path.join(folder, f"locate_{name}.jpg"); cv2.imwrite(p, f)
        ds = [x for x in scene.detect(p, [obj], score_thr=0.4) if x["label"] == obj]
        if not ds: continue
        d0 = ds[0]; x0, y0, x1, y1 = d0["bbox_xyxy"]; H = np.array(h["H_table_to_px"]); Hi = np.linalg.inv(H)
        u, v = (x0 + x1) / 2, y1
        foot = px_to_table(H, u, v)
        away = np.array(px_to_table(H, u, v - 15)) - np.array(foot)
        away = (away / (np.linalg.norm(away) + 1e-9)).tolist()       # ground direction of the viewing ray
        rec = {"camera": name, "score": round(d0["score"], 2), "bottom_mm": foot, "away": [round(a, 3) for a in away],
               "rms_mm": h.get("rms_mm", 10), "bbox": [round(t) for t in d0["bbox_xyxy"]]}
        if want_mask:
            seg = scene.segment(p, [round(t, 1) for t in d0["bbox_xyxy"]])
            poly = seg.get("polygon") or []
            if len(poly) >= 3:
                # bottom part of the mask (lowest 25 % of its height) ~ the footprint edge on the table
                P = np.array(poly, float); vmax, vmin = P[:, 1].max(), P[:, 1].min()
                low = P[P[:, 1] >= vmax - 0.25 * (vmax - vmin)]
                T = cv2.perspectiveTransform(low[:, None, :], Hi)[:, 0].astype(np.float32)
                (cx, cy), (w, hh), ang = cv2.minAreaRect(T)
                rec["foot_rect_mm"] = {"size": [round(float(w), 1), round(float(hh), 1)], "angle_deg": round(float(ang), 1)}
            rec["img_rect"] = seg.get("min_area_rect")
        per.append(rec)
    if not per:
        return None
    return per


def step_auto_pose(d, a):
    import cv2, numpy as np, kin
    import scene
    rr = R()
    if len(a) < 2:
        raise SystemExit('usage: auto_pose "OBJECT" NAME [--height MM] [--no-touch]')
    obj, name = a[0], a[1]
    height = float(a[a.index("--height") + 1]) if "--height" in a else None
    touch = "--no-touch" not in a
    folder = os.path.join(d, "auto_pose", name); os.makedirs(folder, exist_ok=True)
    go_home()
    per = locate_multi(obj, folder)
    if not per:
        raise SystemExit(f"'{obj}' not found in any calibrated camera")
    # depth estimate: smallest footprint dimension seen; footprint centre = bottom point + depth/2 along the view ray
    sizes = [min(r["foot_rect_mm"]["size"]) for r in per if r.get("foot_rect_mm")]
    depth = float(np.clip(np.median(sizes) if sizes else 30.0, 10, 80))
    ests, wts = [], []
    for r in per:
        c = np.array(r["bottom_mm"]) + 0.5 * depth * np.array(r["away"])
        r["centre_mm"] = [round(float(c[0]), 1), round(float(c[1]), 1)]
        ests.append(c); wts.append(r["score"] / max(r["rms_mm"], 3) ** 2)
    C = np.average(np.array(ests), axis=0, weights=wts); cx, cy = float(C[0]), float(C[1])
    spread = float(max(np.linalg.norm(e - C) for e in ests)) if len(ests) > 1 else None
    # long axis on the table: from the camera with the most elongated projected footprint
    rects = [r for r in per if r.get("foot_rect_mm")]
    best = max(rects, key=lambda r: max(r["foot_rect_mm"]["size"]) / max(min(r["foot_rect_mm"]["size"]), 1)) if rects else None
    if best:
        w, hh = best["foot_rect_mm"]["size"]; ang = math.radians(best["foot_rect_mm"]["angle_deg"])
        long_axis = ang if w >= hh else ang + math.pi / 2
        narrow = min(w, hh)
    else:
        long_axis, narrow = 0.0, 30.0
    b = math.atan2(cy, cx)
    roll = roll_for_axis(b, long_axis)
    tz = rr.table_z(cx, cy)
    if tz is None:
        raise SystemExit("no table plane: run `table` first")
    # object height by touch (top), with the same joint-feedback contact signal
    top = None; touch_res = None
    if touch:
        a3t = pick_a3(cx, cy, zs=(Z_HOVER, tz + 15))
        lag_th, load_th = thresholds(d)
        if a3t is not None:
            rr.move_xyz(cx, cy, Z_HOVER, a3=a3t, verbose=False)
            touch_res = _with_low(lambda: touch_probe(cx, cy, a3t, Z_HOVER, tz + 8, lag_th=3.5, load_th=50,
                                                      step_far=6, step_near=3, near_below=tz + 100, hits_needed=1,
                                                      rule="or",
                                                      trace_path=os.path.join(folder, "touch_top.json")),
                                  ignore_table=True)
            if touch_res["contact"] and touch_res["z"] > tz + 8:
                top = touch_res["z"]
            go_home()
    if height is not None:
        gz = tz + height
    elif top is not None:
        gz = max(tz + 12, top - 30)                    # grip ~30 mm below the touched top
    else:
        gz = tz + 20
    a3 = pick_a3(cx, cy, zs=(gz + 60, gz))
    if a3 is None:
        raise SystemExit(f"({cx:.0f},{cy:.0f}) z {gz:.0f}: no feasible pointing-down tool angle")
    # crocodile gripper: the reported tip is the FIXED jaw; put it beside the object, the moving jaw sweeps the other side
    fixed_dir = math.pi / 2 + b - roll
    off = narrow / 2 + 8.0
    tx, ty = cx + off * math.cos(fixed_dir), cy + off * math.sin(fixed_dir)
    q = kin.ik(tx, ty, gz, a3)
    open_w = narrow + 22
    g = round(rr.g_for_width(open_w) + 0.15, 3)        # pick() opens to g - 0.15
    pose = {"xyz": [round(tx, 1), round(ty, 1), round(gz, 1)],
            "joints": [round(v, 4) for v in q] + [round(roll, 4), g], "a3": round(a3, 3),
            "desc": f"auto: {obj}", "saved": time.strftime("%F %T"), "taught": "auto_pose",
            "auto": {"object_centre_mm": [round(cx, 1), round(cy, 1)], "long_axis_deg": round(math.degrees(long_axis), 1),
                     "narrow_mm": round(narrow, 1), "depth_mm": round(depth, 1), "top_z": top, "table_z": round(tz, 1),
                     "cam_spread_mm": None if spread is None else round(spread, 1), "per_camera": per,
                     "touch_signature": (touch_res or {}).get("signature")}}
    import skills
    poses = skills._load(); poses[name] = pose; skills._save(poses)
    rs = skills.record_scene(name)
    pose["record_scene"] = {"ok": rs.get("ok"), "error": rs.get("error")}
    _w(os.path.join(folder, "pose.json"), pose)
    print(f"[auto_pose] {name}: object centre ({cx:.0f},{cy:.0f}) long axis {math.degrees(long_axis):.0f} deg, "
          f"narrow {narrow:.0f} mm, top {top}, grip z {gz:.0f}, roll {roll:.2f}, tip target {pose['xyz']}")
    return pose


# ------------------------------------------------------------------ 7. report
def step_report(d, a):
    j = lambda n: _j(os.path.join(d, n + ".json"))
    L = [f"# Setup report {os.path.basename(d)}", "", f"generated {time.strftime('%F %T')}", ""]
    c = j("connect")
    if c: L += [f"- **connect**: {c.get('port')} {c.get('v')} V, tip {c.get('xyz')}" + (" (RTS reset)" if c.get("reset") else "")]
    s = j("sensors")
    if s: L += [f"- **sensors**: thresholds lag {s['thresholds']['lag_mm']} mm, load jump {s['thresholds']['load_jump']} "
                f"(clear-air lag {s['clear_air']['lag_max']}, jump {s['clear_air']['jump_max']})"]
    ct = j("contact_test")
    if ct:
        L += ["", "### Contact detection comparison (3 touches per row, same spot)", "",
              "| step mm | rule | lag> | load> | hits | detected | z mean | z std | vs plane | load at det | s/touch | score |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in sorted(ct.get("best_per_rule_step", []), key=lambda r: (r["step"], r["score"])):
            L.append(f"| {r['step']:.0f} | {r['rule']} | {r['lag_th']} | {r['load_th']} | {r['hits']} | {r['detected']} | "
                     f"{r['z_mean']} | {r['z_std']} | {r.get('vs_plane_mm')} | {r['press_load']} | {r['secs']} | {r['score']} |")
        L += [f"", f"winner: {ct.get('best')}", ""]
    cm = j("cameras")
    if cm: L += ["- **cameras**: " + ", ".join(f"{k}={v}" for k, v in cm.items() if not k.startswith("_")) +
                 f" (roll-change {cm.get('_roll_change')})"]
    t = j("table")
    if t:
        L += [f"- **table**: {sum(p['status']=='contact' for p in t['points'])}/{len(t['points'])} contacts, "
              f"plane z@origin {t.get('plane', {}).get('z_at_origin')} tilt {t.get('plane', {}).get('tilt_deg')} deg, "
              f"plane rms {t.get('rms_mm')} mm; model {t.get('model')} {t.get('radial_fit')}; vs previous {t.get('vs_previous')}"]
        for p in t["points"]:
            L.append(f"  - ({p['x']:.0f},{p['y']:.0f}) {p['status']} z={p.get('z')} {p.get('signature', p.get('reason', ''))}")
    cc = j("cam_calib")
    if cc:
        L += ["", "### Camera calibration: tip-finding methods", "",
              "| camera | method | tips | inliers | rms px | rms mm | accepted |", "|---|---|---|---|---|---|---|"]
        for n, r in cc["cameras"].items():
            for m, f in r["fits"].items():
                L.append(f"| {n} | {m} | {f.get('n')} | {f.get('inliers')} | {f.get('rms_px')} | {f.get('rms_mm')} | {f.get('accepted')} |")
        if cc.get("ref"):
            L += ["", f"Locating `{cc['ref']['object']}` (reference {cc['ref']['xy']}):", "",
                  "| method | depth | fused xy | fused err mm | per-camera err mm |", "|---|---|---|---|---|"]
            for m, r in cc["methods"].items():
                for dm, l in (r.get("locate") or {}).items():
                    L.append(f"| {m} | {dm} | {l['fused_xy']} | {l['fused_err_mm']} | {l['per_camera_err_mm']} |")
        L += ["", f"per-camera method: {cc.get('per_camera_method')}; live homography: {cc.get('homography_decisions')}",
              f"reference error old vs new H: {cc.get('ref_old_vs_new_mm')}",
              f"global best tip method: **{cc.get('winner')}**; locate: {cc.get('locate_best')}",
              f"vs previous homography (same pixel → table): {cc.get('vs_previous')}", ""]
    sv = j("survey")
    if sv:
        L.append(f"- **survey**: {len(sv['items'])} detections; warnings:")
        L += [f"  - {w}" for w in sv["warnings"]] or ["  - none"]
    errs = j("errors")
    if errs: L += ["", "## Failed steps"] + [f"- {k}: {v}" for k, v in errs.items()]
    open(os.path.join(d, "REPORT.md"), "w", encoding="utf-8").write("\n".join(L) + "\n")
    print("\n".join(L))
    return {"report": os.path.join(d, "REPORT.md")}


def step_plan(d, a):
    for p in probe_plan(avoid=parse_avoid(a)): print(p)
    return {}


STEPS = {"connect": step_connect, "sensors": step_sensors, "contact_test": step_contact_test, "contact_eval": step_contact_eval, "cameras": step_cameras, "table": step_table,
         "cam_calib": step_cam_calib, "survey": step_survey, "auto_pose": step_auto_pose, "report": step_report,
         "plan": step_plan, "home": lambda d, a: print(go_home())}
ALL = ["connect", "sensors", "cameras", "table", "cam_calib", "survey"]


def main(argv):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")    # Windows console is cp1252
    except Exception:
        pass
    args = [x for x in argv[1:] if x != "--new"]
    if not args or args[0] not in STEPS and args[0] != "all":
        print(__doc__); return 1
    new = "--new" in argv or args[0] == "all"
    d = setup_dir(new=new)
    if args[0] == "all":
        steps, rest = ALL, args[1:]
    elif args[0] == "auto_pose":
        steps, rest = ["auto_pose"], args[1:]
    else:
        steps = [s for s in args if s in STEPS]
        rest = [s for s in args if s not in STEPS]
    errors = _j(os.path.join(d, "errors.json"), {}) or {}
    t_all = time.time()
    for st in steps:
        t0 = time.time()
        print(f"\n===== {st} =====")
        try:
            STEPS[st](d, rest)
            errors.pop(st, None)
        except SystemExit as e:
            errors[st] = str(e); print(f"[{st}] FAILED: {e}")
            if st == "connect": break
        except Exception as e:
            errors[st] = f"{type(e).__name__}: {e}"; traceback.print_exc()
            try:
                if st not in ("report", "plan", "contact_eval"):     # only motion steps can leave the arm low
                    go_home()
            except Exception:
                pass
            if st == "connect": break
        print(f"[{st}] {time.time() - t0:.0f} s")
        _w(os.path.join(d, "errors.json"), errors)
    if args[0] == "all":
        step_report(d, [])
        print(f"total {time.time() - t_all:.0f} s")
    if any(st in ("connect", "cameras", "table", "cam_calib") for st in steps):
        print("\n>>> live calibration changed: RESTART server.py / agent sessions (they cache PORT, TABLE, cameras at import)")
    return 1 if any(s in errors for s in steps) else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
