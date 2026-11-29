"""Whip throw: wrist + elbow flick. `plan` is offline. Every frame is pose-checked; predicted landing must stay on the table."""
import sys, json, math, numpy as np
import roarm as R, kin, dance as D
mj = lambda u: 10*u**3 - 15*u**4 + 6*u**5
B = 0.0; MAX_TIP = 1.4; MAX_LAND = 620.0
def q_at(t, A, Z, T):
    u = mj(min(1, max(0, t / T))); return [B] + [a + (z - a) * u for a, z in zip(A, Z)]
def plan(A, Z, T):
    ts = np.arange(0, T + .001, .01); X = []
    for t in ts:
        q = q_at(t, A, Z, T); R.check_pose(q); assert D._clearance(q)[0] > 60, "clearance"; X.append(kin.fk(*q))
    import itertools
    for c in itertools.product(*zip(A, Z)): R.check_pose([B] + list(c)); assert D._clearance([B] + list(c))[0] > 50, "corner clearance"
    X = np.array(X) / 1000; V = np.gradient(X, .01, axis=0); sp = np.linalg.norm(V, axis=1); jv = [abs(z - a) * 1.875 / T for a, z in zip(A, Z)]
    out = []
    for i in range(len(ts)):
        z0 = X[i, 2] - R.table_z(*(X[i, :2] * 1000)) / 1000 - .03; vz = V[i, 2]; tf = (vz + math.sqrt(vz * vz + 2 * 9.81 * z0)) / 9.81
        out.append((ts[i], sp[i], (X[i, 0] + V[i, 0] * tf) * 1000))
    b = max(out, key=lambda o: o[2]); return {"peak_tip_m_s": round(float(sp.max()), 2), "joint_vel": [round(v, 1) for v in jv], "best_release_s": round(float(b[0]), 2), "max_land_x": round(float(b[2])), "tip_from": X[0].round(2).tolist(), "tip_to": X[-1].round(2).tolist()}
A, Z = [.05, 2.1, .9], [.05, 1.75, -.4]
THROW_LOAD = 600          # user-approved 2026-11-29 17:05, for the throw window only; R.MAX_LOAD (400) is always restored
def whip(T, tr, g_hold, roll, acc=40):
    saved = R.MAX_LOAD; R.MAX_LOAD = THROW_LOAD
    try: return _whip(T, tr, g_hold, roll, acc)
    finally: R.MAX_LOAD = saved
def _whip(T, tr, g_hold, roll, acc):
    """Swing; command the jaws open at tr. Returns [(t, t_joint, g)], max |load|."""
    import time, dance_lab as L
    p = plan(A, Z, T); assert p["peak_tip_m_s"] <= MAX_TIP and p["max_land_x"] <= MAX_LAND, p
    st = R.status(); R.check_health(st); R.seed_last_cmd(st); s = R.open_serial(); log = []; buf = b""; ml = 0
    try:
        for a in ([.05, 1.95, .4], A): R.move_joints([B] + a, s=s, verbose=False)
        time.sleep(.5); s.timeout = 0; s.reset_input_buffer(); t0 = time.monotonic(); nxt = ask = 0
        while True:
            t = time.monotonic() - t0
            if t > T + .7: break
            if t >= nxt: q = q_at(t, A, Z, T); L.send(s, {"b": q[0], "s": q[1], "e": q[2], "t": q[3], "r": roll}, acc, "T102", 2.0 if t >= tr else g_hold); nxt = t + .025
            if t >= ask: s.write(b'{"T":105}\n'); ask = t + .05
            buf += s.read(4096)
            while b"\n" in buf:
                l, buf = buf.split(b"\n", 1)
                if b'"T":1051' in l:
                    try: f = json.loads(l)
                    except Exception: continue
                    log.append((round(time.monotonic() - t0, 3), round(f["t"], 3), round(f["g"], 3))); ml = max([ml] + [abs(f.get("t" + k, 0)) for k in "BSETR"]); R.check_health(f)
            time.sleep(.003)
        s.timeout = .1; time.sleep(.3); R.move_joints([B, .05, 1.95, .4], s=s, verbose=False); return log, ml
    except R.SafetyError:
        s.timeout = .1; st = R._query(s, tries=3)
        if st is not None: R.hold_here(s, st)
        raise
    finally: s.close()
def sweep():
    import time
    st = R.status(); R.check_health(st); ok = None; res = []
    for acc, T in ((60, 1.0), (60, .85), (60, .75), (60, .65), (0, .58), (0, .5)):
        try: log, ml = whip(T, 9, 2.2, R.status()["r"], acc)
        except R.SafetyError as e: print("SWEEP", acc, T, "STOPPED", e, flush=True); break
        v = float(np.max(np.abs(np.gradient([x[1] for x in log], [x[0] for x in log])))); d = {"acc": acc, "T": T, "max_load": ml, "wrist_vel": round(v, 2)}; print("SWEEP", json.dumps(d), flush=True); res.append(d)
        if ml <= 600: ok = d
        if ml > 620: break
        time.sleep(.6)
    json.dump({"best": ok, "all": res}, open("logs/whip_best.json", "w")); print("FASTEST SAFE", json.dumps(ok))
    R.move_joints([B, .05, 1.95, .4], verbose=False)
def run(n):
    import os, time; os.environ["ROARM_NARRATE"] = "1"; os.environ["ROARM_ASK_HELP"] = "0"
    import cubes, cubepick as CP, skills as S
    # both cameras: they agree to <10 mm again (17:26)
    st = R.status(); S._open_to(R.g_for_width(60)); time.sleep(.3)
    BP = json.load(open("logs/whip_best.json"))["best"]; T0 = BP["T"]; ACC = BP["acc"]
    best = None; T = T0; tr = .12 * T / .65
    for i in range(n):
        for w in range(12):
            c = cubes.find_cubes()["cubes"].get("B"); rad = c and math.hypot(*c["xy_mm"])
            if rad and 150 < rad < 275: break
            if w % 3 == 0: S.say("Could someone put the cube a hand's width in front of me, please?", volume=80)
            time.sleep(6)
        else: print(json.dumps({"trial": i + 1, "pick": False, "why": "cube not in reach"}), flush=True); continue
        time.sleep(3)                                                  # hands clear
        S.say(f"Whip throw {i + 1}. Picking up the cube."); r = CP.pick_cube("B", ask_help=False); st = R.status()
        if not (r.get("lifted") and 1.6 < st["g"] < 2.85 and st["tG"] < -100): print(json.dumps({"trial": i + 1, "pick": False}), flush=True); continue
        S.say("Three. Two. One. Throw!", volume=70); log, ml = whip(T, tr, min(3.1, round(st["g"] + .3, 3)), st["r"], ACC); time.sleep(1.5)
        g0 = log[0][2]; rel = next((t for t, w, g in log if g < g0 - .12), None); c = cubes.find_cubes()["cubes"].get("B"); d = {"trial": i + 1, "pick": True, "T": T, "tr": round(tr, 3), "jaw_open_t": rel, "max_load": ml, "land": c and c["xy_mm"]}
        if c:
            x = c["xy_mm"][0]; d["dist_mm"] = round(x)
            if best is None or x > best[0]: best = (x, tr, T); msg = f"{x / 10:.0f} centimetres. That is my best."
            else: msg = f"{x / 10:.0f} centimetres. Keeping the better timing."
            S.say(msg, volume=70)
        lag = (rel - tr) if rel else .2; tr = max(0.0, .38 * T - lag if i % 2 == 0 else (best[1] if best else tr) + .05)          # aim for the jaws to open near the predicted best release
        print(json.dumps(d), flush=True); open("logs/throw_trials.jsonl", "a").write(json.dumps({"t": time.time(), "kind": "whip", **d}) + "\n")
    S.rest()
if __name__ == "__main__":
    if sys.argv[1:2] == ["sweep"]: sweep(); sys.exit()
    if sys.argv[1:2] == ["run"]: run(int(sys.argv[2])); sys.exit()
    for A, Z in (([.05, 2.1, .9], [.05, 1.75, -.4]), ([-.2, 2.3, .8], [.1, 1.8, -.4]), ([-.1, 2.1, .9], [.1, 1.8, -.2]), ([0, 2.0, 1.0], [.05, 1.7, -.2])):
        for T in (.5, .65, .8):
            try: r = plan(A, Z, T); print(A, Z, T, r, "OK" if r["peak_tip_m_s"] <= MAX_TIP and r["max_land_x"] <= MAX_LAND else "too hard")
            except Exception as e: print(A, Z, T, "REFUSED", type(e).__name__, str(e)[:70]); break
