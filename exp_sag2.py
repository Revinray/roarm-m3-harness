import json, roarm as R
rows = json.load(open("logs/sag_samples.json"))[:8]
with R.open_serial() as s:
    home = [R._query(s)[k] for k in "bset"]
    for r in rows:
        q = r["cmd"]; c = R.move_joints(q, s=s, verbose=False)
        d = [c[k] - v for k, v in zip("bset", q)]
        print("cmd s=%+.2f e=%.2f  old err s=%+.3f e=%+.3f  NEW err s=%+.3f e=%+.3f t=%+.3f" % (q[1], q[2], r["got"][1]-q[1], r["got"][2]-q[2], d[1], d[2], d[3]))
        R.move_joints(home, s=s, verbose=False)
