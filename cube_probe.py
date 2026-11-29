"""Hover the wrist camera above (x,y) pointing down and detect cube tags. usage: cube_probe.py x y [clear_mm] [roll]"""
import sys, json, math, cv2, numpy as np
import roarm as R, kin, cubes
A3 = 3.0
x, y = float(sys.argv[1]), float(sys.argv[2])
clear = float(sys.argv[3]) if len(sys.argv) > 3 else 90
z = R.table_z(x, y) + cubes.CUBE_MM + clear
st = R.status(); R.seed_last_cmd(st)
R.move_xyz(x, y, z, a3=A3, verbose=False)
if len(sys.argv) > 4:
    R.send({"T": 101, "joint": 5, "rad": float(sys.argv[4]), "spd": 0, "acc": 10}, wait=1.5)
R.send({"T": 114, "led": 40}, wait=0.2)
f = cubes.grab(1, 15)
R.send({"T": 114, "led": 0}, wait=0.2)
st = R.status()
cv2.imwrite("captures/cubes/wrist_probe.jpg", f)
c, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
out = []
if ids is not None:
    for cc, i in zip(c, ids.ravel()):
        p = cc.reshape(4, 2); e = p[1] - p[0]
        out.append({"id": int(i), "ctr": [round(float(v)) for v in p.mean(0)], "edge_ang_deg": round(math.degrees(math.atan2(e[1], e[0])), 1),
                    "side_px": round(float(np.linalg.norm(e)), 1)})
print(json.dumps({"tip": [round(st[k], 1) for k in "xyz"], "joints": [round(st[k], 3) for k in "bsetrg"], "tags": out, "img": f.shape[:2]}))
