"""Collect commanded vs reached joints at random FK-checked poses (approach each from home to keep direction consistent)."""
import json, random, time, roarm as R
random.seed(7)
poses = []
while len(poses) < 20:
    q = [0.0, random.uniform(-0.6, 0.35), random.uniform(1.3, 2.05), random.uniform(-0.7, 1.1)]
    try: R.check_pose(q); poses.append(q)
    except R.SafetyError: pass
rows = []
with R.open_serial() as s:
    home = [R._query(s)[k] for k in "bset"]
    for q in poses:
        # FK-checked joint path home -> q
        R.move_joints(q, s=s, verbose=False)
        c = R._settle(s); R.check_health(c)
        rows.append({"cmd": q, "got": [c[k] for k in "bset"], "xyz": [c[k] for k in "xyz"],
                     "load": [c["t" + k] for k in "BSET"]})
        d = [round(g - cq, 3) for g, cq in zip(rows[-1]["got"], q)]
        print("cmd s=%+.2f e=%.2f t=%+.2f  err s=%+.3f e=%+.3f t=%+.3f  loadS=%d loadE=%d" % (q[1], q[2], q[3], d[1], d[2], d[3], rows[-1]["load"][1], rows[-1]["load"][2]))
        R.move_joints(home, s=s, verbose=False)
json.dump(rows, open("logs/sag_samples.json", "w"))
