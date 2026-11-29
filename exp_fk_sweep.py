"""Collect (joint angles -> firmware-reported tip xyz) samples near home for fitting kinematics."""
import json, time, itertools, roarm as R
s = R.open_serial()
def jmove(j, rad):
    s.write((json.dumps({"T":101,"joint":j,"rad":rad,"spd":0,"acc":10},separators=(",",":"))+"\n").encode())
def wait_settle():
    prev = R._query(s)
    for _ in range(20):
        time.sleep(0.3); cur = R._query(s)
        if cur and prev and max(abs(cur[k]-prev[k]) for k in "xyz") < 0.3: return cur
        prev = cur or prev
    return prev
samples = []
try:
    for sh, el, wt in itertools.product((0.0, -0.1, 0.1), (1.6, 1.8, 2.0), (0.0, -0.3, 0.3)):
        jmove(2, sh); jmove(3, el); jmove(4, wt)
        c = wait_settle(); R.check_health(c)
        rec = {k: c[k] for k in ("b","s","e","t","r","x","y","z","tit")}
        samples.append(rec)
        print(f"cmd s={sh:+.1f} e={el:.1f} t={wt:+.1f} -> got s={c['s']:+.3f} e={c['e']:.3f} t={c['t']:+.3f}  xyz=({c['x']:.0f},{c['y']:.0f},{c['z']:.0f})")
        if c["x"] > R.LIMITS["x"][1] or c["z"] < 40:
            print("LIMIT — aborting sweep"); break
finally:
    jmove(4, 0.0); jmove(3, 1.6); jmove(2, 0.0); time.sleep(1.5)
    json.dump(samples, open("logs/fk_samples.json","w"), indent=0)
    s.close()
