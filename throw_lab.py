"""Learn to toss a cube to a target: pick -> swing the base -> open the jaws at time tr -> measure landing -> correct tr.
Gentle by construction: base speed stays under the dance cap (1.5 rad/s), tip ~15 cm above the table, every pose checked.
  python throw_lab.py check | run [trials] [target_angle_rad]"""
import os, sys, json, time, math
import numpy as np, cv2
os.environ["ROARM_NARRATE"] = "1"; os.environ["ROARM_ASK_HELP"] = "0"
import roarm as R, kin, cubes, cubepick as CP, skills as S, dance_lab as L, dance as D
HERE = os.path.dirname(os.path.abspath(__file__)); LOG = os.path.join(HERE, "logs", "throw_trials.jsonl")
full = cubes.find_cubes_tagplane; cubes.find_cubes = lambda *a, **k: full(["front"])     # back camera moved
B0, B1, SECS = -0.65, 0.60, 1.35                                  # swing; min-jerk peak = 1.875*0.9/1.25 = 1.35 rad/s
Q = {"s": .05, "e": 1.95, "t": .4}
mj = lambda u: 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
def check():
    clr = 1e9
    for b in np.linspace(B0, B1, 13): R.check_pose([b, Q["s"], Q["e"], Q["t"]]); clr = min(clr, D._clearance([b, Q["s"], Q["e"], Q["t"]])[0])
    return round(clr), round(1.875 * (B1 - B0) / SECS, 2)
MAXLOAD = [0]
def toss(tr, g_hold, roll, acc=60):
    MAXLOAD[0] = 0
    st = R.status(); R.check_health(st); R.seed_last_cmd(st); s = R.open_serial(); log = []; buf = b""
    try:
        R.move_joints([0, Q['s'], Q['e'], Q['t']], s=s, verbose=False); R.move_joints([B0, Q["s"], Q["e"], Q["t"]], s=s, verbose=False); time.sleep(.5); s.timeout = 0; s.reset_input_buffer(); t0 = time.monotonic(); nxt = ask = 0; opened = False
        while True:
            t = time.monotonic() - t0
            if t > SECS + .5: break
            if t >= nxt:
                b = B0 + (B1 - B0) * mj(min(1, t / SECS)); opened = opened or t >= tr
                L.send(s, {"b": float(b), **Q, "r": roll}, acc, "T102", 2.0 if opened else g_hold); nxt = t + .03
            if t >= ask: s.write(b'{"T":105}\n'); ask = t + .05
            buf += s.read(4096)
            while b"\n" in buf:
                l, buf = buf.split(b"\n", 1)
                if b'"T":1051' in l:
                    try: f = json.loads(l)
                    except Exception: continue
                    log.append((round(time.monotonic() - t0, 3), round(f["b"], 3), round(f["g"], 3))); MAXLOAD[0] = max([MAXLOAD[0]] + [abs(f.get('t' + k, 0)) for k in 'BSETR']); R.check_health(f)
            time.sleep(.004)
        s.timeout = .1; return log
    except R.SafetyError:
        s.timeout = .1; st = R._query(s, tries=3)
        if st is not None: R.hold_here(s, st)
        raise
    finally: s.close()
def sweep():
    global SECS
    ok = None; res = []
    for T in (1.25, 1.0, .85, .72, .62):
        SECS = T; c, v = check(); tip = v * .28
        if tip > 1.2: break
        try: log = toss(9, 3.1, R.status()["r"])
        except R.SafetyError as e: print("SWEEP", T, "STOPPED", e, flush=True); break
        d = {"T": T, "cmd_peak": v, "peak_b_vel": round(float(np.max(np.gradient([x[1] for x in log], [x[0] for x in log]))), 2), "max_load": MAXLOAD[0]}; print("SWEEP", json.dumps(d), flush=True); res.append(d)
        if d["max_load"] <= 300: ok = d
        if d["max_load"] > 340: break
    json.dump({"best": ok, "all": res}, open(os.path.join(HERE, "logs", "throw_best.json"), "w")); print("FASTEST SAFE", json.dumps(ok)); S.rest()
if __name__ == "__main__":
    if sys.argv[1] == "sweep": sweep(); sys.exit()
    _bp = os.path.join(HERE, "logs", "throw_best.json")
    if os.path.exists(_bp) and json.load(open(_bp))["best"]: SECS = json.load(open(_bp))["best"]["T"]
    print("clearance mm, peak rad/s", check())
    c = cubes.find_cubes()["cubes"]; print({k: v["xy_mm"] for k, v in c.items()})
    if sys.argv[1] == "check":
        cv2.imwrite(os.path.join(HERE, "captures", "cams", "throw_scene.jpg"), cv2.hconcat([cv2.resize(cubes.grab(i), (800, 450)) for i in (2, 3)])); sys.exit()
    n = int(sys.argv[2]); target = float(sys.argv[3]); tr = .40 * SECS; hist = []
    for i in range(n):
        S.say(f"Throw {i + 1}. Picking up the cube."); r = CP.pick_cube("B", ask_help=False); st = R.status()
        if not (r.get("lifted") and 1.6 < st["g"] < 2.85 and st["tG"] < -100): print(json.dumps({"trial": i + 1, "pick": False}), flush=True); continue
        S.say("Three. Two. One. Throw!", volume=70); log = toss(tr, min(3.1, round(st["g"] + .3, 3)), st["r"]); time.sleep(1.5)
        g0 = log[0][2]; rel = next(((t, b) for t, b, g in log if g < g0 - .12), None)
        seen = cubes.find_cubes()["cubes"].get("B"); d = {"trial": i + 1, "pick": True, "tr": round(tr, 3), "jaw_open_t": rel and rel[0], "jaw_open_b": rel and rel[1], "max_load": MAXLOAD[0], "peak_b_vel": round(float(np.max(np.gradient([x[1] for x in log], [x[0] for x in log]))), 2)}
        if seen:
            x, y = seen["xy_mm"]; ang = math.atan2(y, x); err = ang - target; d.update(land=[x, y], land_angle=round(ang, 3), err_deg=round(math.degrees(err), 1)); hist.append((tr, err))
            if len(hist) > 1 and abs(hist[-1][0] - hist[-2][0]) > .01 and (hist[-1][1] - hist[-2][1]) * (hist[-1][0] - hist[-2][0]) > 0: slope = (hist[-1][1] - hist[-2][1]) / (hist[-1][0] - hist[-2][0])
            else: slope = 1.5
            tr = min(.8 * SECS, max(.1, tr - .8 * err / max(.5, slope)))
        else: d["land"] = None
        print(json.dumps(d), flush=True); open(LOG, "a").write(json.dumps({"t": time.time(), **d}) + "\n")
        if seen: S.say(f"Missed the target by {abs(d['err_deg']):.0f} degrees. Adjusting.")
    S.rest()
