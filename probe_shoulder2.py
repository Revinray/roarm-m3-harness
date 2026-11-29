import json, math, roarm as R, kin
b = 0.6; z = -40; a3 = 3.0
pts = [(r * math.cos(b), r * math.sin(b), z) for r in range(220, 321, 10)]
qs = [kin.ik(*p, a3) for p in pts]
for q in qs: R.check_pose(q) if q[1] <= R.JOINT_RANGE["s"][1] else (R.check_target(*kin.fk(*q)), R.check_target(*kin.fk(*[a+d for a,d in zip(q,R.SAG)])))
log = []
R.move_xyz(*pts[0], a3=a3, verbose=False)          # start (s=0.25, inside verified range)
with R.open_serial() as s:
    try:
        for p, q in zip(pts, qs):
            pre = [q[0], q[1] - 0.06, q[2] - 0.08, q[3]]          # downhill final approach
            R._send_joints(s, pre); R._settle(s, timeout=3)
            R._send_joints(s, q); c = R._settle(s); R.check_health(c)
            row = dict(cmd_s=round(q[1],3), got_s=round(c["s"],3), got_e=round(c["e"],3), loadS=c["tS"], loadE=c["tE"],
                       tip=[round(c[k]) for k in "xyz"], want=[round(v) for v in p])
            print(row); log.append(row)
            if abs(c["s"] - q[1]) > 0.06 or abs(c["tS"]) > 350: print("STOP: tracking/load"); break
    finally:
        pass
    json.dump(log, open("logs/probe_shoulder_fwd2.json", "w"))
