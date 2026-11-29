"""Autoresearch for a fast, smooth, beat-locked dance. The arm follows continuous curves (no keyframe stops), joint feedback
is sampled while it moves, and fixed code scores it: speed, stall time, jerk, tracking, beat sync. Best drive settings are kept.
  python dance_lab.py test | search [bpm] | perform <bpm> [secs]
"""
import sys, os, json, time, math, itertools, threading
import numpy as np
import roarm as R, kin, dance as D
HERE = os.path.dirname(os.path.abspath(__file__)); BEST = os.path.join(HERE, "logs", "dance_best.json")
J = "bsetr"; STAGE = {"b": 0.0, "s": 0.05, "e": 1.95, "t": 0.4, "r": 0.0}
VCAP = {"b": 1.5, "s": 0.8, "e": 0.8, "t": 1.3, "r": 1.1}       # rad/s peak commanded
UP = os.environ.get("DANCE_UP") == "1"; UP_D = {"s": 0.0, "e": -.40, "t": -.50}; G_HOLD = [3.1]
SECT = [  # (joint: (amplitude, period in beats, phase in beats)) per 8-beat section; amplitudes auto-limited by VCAP
 {"b": (.55, 4, 0), "e": (.16, 2, 0), "t": (.30, 2, .5), "r": (.5, 4, 1)},
 {"b": (.30, 2, 0), "s": (.10, 2, .5), "e": (.14, 2, 1), "t": (.35, 2, 0), "r": (.8, 4, 0)},
 {"b": (.60, 8, 0), "s": (.10, 4, 0), "e": (.18, 4, 1), "t": (.30, 1, 0), "r": (.9, 2, 0)},
 {"b": (.45, 4, 1), "s": (.08, 2, 0), "e": (.16, 2, .5), "t": (.40, 2, 1), "r": (.6, 2, .5)}]
def amp(j, a, per, bpm): return min(a * (.5 if j == 'r' and G_HOLD[0] < 3.05 else 1), VCAP[j] * (60 / bpm) * per / (2 * math.pi))
def pose(t, bpm, secs):
    beat = t * bpm / 60; q = dict(STAGE); x = beat / 8; i = int(x); u = x - i; w = 0.5 - 0.5 * math.cos(math.pi * min(1, max(0, (u - .75) / .25)))
    up = (0.5 - 0.5 * math.cos(2 * math.pi * beat / 16)) if UP else 0      # slow reach toward the ceiling, peak at beat 8, 24, ...
    env = min(1, t / 1.6, max(0, (secs - t) / 1.6)); env = 0.5 - 0.5 * math.cos(math.pi * env)
    for k, g in ((i, 1 - w), (i + 1, w)):
        for j, (a, per, ph) in SECT[k % len(SECT)].items(): q[j] += g * env * (.45 if UP and j in 'set' else 1) * amp(j, a, per, bpm) * math.sin(2 * math.pi * (beat + ph) / per)
    e2 = env * up; q['e'] += UP_D['e'] * e2; q['t'] += UP_D['t'] * e2; q['s'] += UP_D['s'] * e2
    return q
def check(bpm, secs):
    """Frames AND every corner of the joint box the dance uses must be safe (joints lag each other)."""
    fr = [pose(t, bpm, secs) for t in np.arange(0, secs, .05)]
    lo = {j: min(f[j] for f in fr) for j in J}; hi = {j: max(f[j] for f in fr) for j in J}; clr = 1e9
    for c in itertools.product(*[(lo[j], hi[j]) for j in "bset"]):
        R.check_pose(list(c)); clr = min(clr, D._clearance(list(c))[0])
    for j in J:
        l, h = D.DANCE_RANGE[j]; assert l <= lo[j] and hi[j] <= h, (j, lo[j], hi[j])
    R.check_roll(lo["r"]); R.check_roll(hi["r"])
    if clr < 70: raise R.SafetyError(f"corner clearance {clr:.0f} mm < 70")
    return round(clr)
def send(s, q, acc, mode, g=None):
    g = G_HOLD[0] if g is None else g
    if mode == "T102":
        m = {"T": 102, "base": q["b"], "shoulder": q["s"], "elbow": q["e"], "wrist": q["t"], "roll": q["r"], "hand": g, "spd": 0, "acc": acc}
        s.write((json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in m.items()}, separators=(",", ":")) + "\n").encode())
    else:
        for j in J: s.write((json.dumps({"T": 101, "joint": R.JOINT_ID[j], "rad": round(q[j], 4), "spd": 0, "acc": acc}, separators=(",", ":")) + "\n").encode())
def perform(bpm, secs, hz, acc, mode="T102", lead=0.0):
    st = R.status(); STAGE["r"] = max(-1.6, min(1.6, round(st["r"], 3)))      # dance around the current wrist angle: never snap the roll
    clr = check(bpm, secs); R.check_health(st); R.seed_last_cmd(st)
    s = R.open_serial(); log = []; buf = b""; bad = 0
    try:
        R.move_joints([STAGE[j] for j in "bset"], s=s, verbose=False); time.sleep(.4); s.timeout = 0; s.reset_input_buffer()
        t0 = time.monotonic(); nxt = 0.0; ask = 0.0
        while True:
            t = time.monotonic() - t0
            if t >= secs: break
            if t >= nxt: send(s, pose(min(secs, t + lead), bpm, secs), acc, mode); nxt = max(nxt + 1 / hz, t)
            if t >= ask: s.write(b'{"T":105}\n'); ask = t + .05
            buf += s.read(4096)
            while b"\n" in buf:
                l, buf = buf.split(b"\n", 1)
                if b'"T":1051' in l:
                    try: f = json.loads(l)
                    except Exception: continue
                    log.append((time.monotonic() - t0, {k: f[k] for k in J}))
                    R.check_health(f)
            if t > 3 and (not log or t - log[-1][0] > 1.5): raise R.SafetyError("feedback lost")
            time.sleep(.004)
        s.timeout = .1; time.sleep(.4); R.move_joints([STAGE[j] for j in "bset"], s=s, verbose=False)
        return log, clr
    except (R.SafetyError, KeyboardInterrupt):
        s.timeout = .1; st = R._query(s, tries=3)
        if st is not None: R.hold_here(s, st)
        raise
    finally: s.close()
def score(log, bpm, secs):
    T = np.array([x[0] for x in log]); g = np.arange(1.8, secs - 1.8, .05); P = {j: np.interp(g, T, [x[1][j] for x in log]) for j in J}
    C = {j: np.array([pose(t, bpm, secs)[j] for t in g]) for j in J}; k = np.ones(3) / 3
    V = np.array([np.gradient(np.convolve(P[j], k, "same"), .05) for j in J])[:, 3:-3]; VC = np.array([np.gradient(C[j], .05) for j in J])[:, 3:-3]
    sp, spc = np.sqrt((V ** 2).sum(0)), np.sqrt((VC ** 2).sum(0))
    jerk = lambda v: float(np.sqrt((np.gradient(np.gradient(v, .05, axis=1), .05, axis=1) ** 2).sum(0).mean()) / max(np.sqrt((v ** 2).sum(0)).mean(), 1e-6))
    lags = range(0, 16); co = [np.mean([np.corrcoef(P[j][l:], C[j][:len(g) - l])[0, 1] for j in J if C[j].std() > .02]) for l in lags]; L = int(np.argmax(co))
    r = {"samples_hz": round(len(T) / secs, 1), "speed_rad_s": round(float(sp.mean()), 2), "speed_kept": round(float(sp.mean() / spc.mean()), 2),
         "stall_pct": round(float((sp < .15 * spc.mean()).mean() * 100), 1), "jerk_ratio": round(jerk(V) / jerk(VC), 2), "track_corr": round(float(co[L]), 3), "lag_ms": L * 50}
    r["score"] = round(100 * max(0, r["track_corr"]) * min(1, r["speed_kept"]) / max(1, r["jerk_ratio"]) ** .5 * (1 - r["stall_pct"] / 100), 1); return r
if __name__ == "__main__":
    c = sys.argv[1]
    if c == "test":
        st = R.status(); R.check_health(st); R.seed_last_cmd(st); print("corner clearance mm", {b: check(b, 24) for b in (80, 100, 112, 130)})
        R.move_joints([STAGE[j] for j in "bset"], verbose=False); s = R.open_serial(); send(s, {**STAGE, "b": .1}, 60, "T102"); time.sleep(1.2); s.close(); st = R.status(); print("T102 test b=0.1 ->", {j: round(st[j], 3) for j in J}, "g", round(st["g"], 2))
    elif c == "search":
        bpm = float(sys.argv[2]) if len(sys.argv) > 2 else 112; res = []
        for mode, hz, acc in [("T101", 10, 60), ("T102", 5, 20), ("T102", 10, 20), ("T102", 10, 60), ("T102", 20, 60), ("T102", 20, 120), ("T102", 20, 0)]:
            try: log, clr = perform(bpm, 12.8, hz, acc, mode); r = {"mode": mode, "hz": hz, "acc": acc, **score(log, bpm, 12.8)}
            except Exception as e: r = {"mode": mode, "hz": hz, "acc": acc, "score": -1, "error": f"{type(e).__name__}: {e}"}
            print(json.dumps(r), flush=True); res.append(r)
            fails = [x for x in res[-2:] if x["score"] < 0]; time.sleep(2)
            if len(fails) == 2: break
        b = max(res, key=lambda r: r["score"]); json.dump({"best": b, "all": res, "bpm": bpm}, open(BEST, "w"), indent=1); print("BEST", json.dumps(b))
    elif c == "perform":
        b = json.load(open(BEST))["best"]; bpm = float(sys.argv[2]); secs = float(sys.argv[3]) if len(sys.argv) > 3 else 24
        log, clr = perform(bpm, secs, b["hz"], b["acc"], b["mode"], b["lag_ms"] / 1000); r = score(log, bpm, secs); print(json.dumps({"bpm": bpm, **r})); open(os.path.join(HERE, "logs", "dance_runs.jsonl"), "a").write(json.dumps({"t": time.time(), "bpm": bpm, **r}) + "\n")
