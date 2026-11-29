import json, roarm as R, kin
path = [(0.0,1.25,1.0),(0.05,1.25,0.95),(0.1,1.25,0.95),(0.15,1.25,0.9),(0.2,1.25,0.85),(0.25,1.25,0.85),(0.3,1.25,0.8),(0.35,1.25,0.75)]
with R.open_serial() as s:
    home = [R._query(s)[k] for k in "bset"]
    for q in [(0,)+p for p in path]: R.check_target(*kin.fk(*q))   # pre-check whole path
    log = []
    try:
        for q in [(0,)+p for p in path]:
            R._send_joints(s, q); c = R._settle(s); R.check_health(c)
            row = (q[1], round(c["s"],3), round(c["e"],3), round(c["t"],3), c["tS"], round(c["x"]), round(c["z"]))
            print("cmd s=%.2f got s=%.3f e=%.3f t=%.3f loadS=%d  tip x=%d z=%d" % row); log.append(row)
            if abs(c["s"] - q[1]) > 0.06 or abs(c["tS"]) > 350: print("STOP: not following / load"); break
    finally:
        R._send_joints(s, (0,0,1.25,1.0)); R._settle(s); R._send_joints(s, home); R._settle(s)
    json.dump(log, open("logs/probe_shoulder_fwd.json","w"))
