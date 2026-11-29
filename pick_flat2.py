"""Flat-box pick with CLOSED-LOOP final descent (move_xyz corrections on), floor margin 4 mm, camera lift check."""
import sys, time, cv2, numpy as np, roarm as R
from find_color import find
X, Y, ROLL = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]); A3 = 3.0
def grab(cam=4):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); return f
def grip(g): R.send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.5)
f0 = grab(); b0 = find(f0, lo=(78, 90, 90), hi=(100, 255, 255), min_area=500); print("box px before", b0[:5] if b0 else None)
R.move_xyz(X, Y, -40, a3=A3, verbose=False)
R.send({"T": 101, "joint": 5, "rad": ROLL, "spd": 0, "acc": 10}, wait=1.5); grip(1.9)
zt = R.table_z(X, Y) + 4
with R.grasp_mode():
    R.SAG_CHECK = False; R.FLOOR_MARGIN_MM = 3.0
    try:
        for z in (-70, -90, zt + 8, zt):
            c = R.move_xyz(X, Y, z, a3=A3, verbose=False, tol=1.5)
            print(f"  descend z={z:.0f}: at ({c['x']:.1f},{c['y']:.1f},{c['z']:.1f}) err {c['_err_mm']}")
        g = 1.9; held = False
        while g < 3.12:
            g += 0.05; grip(g); st = R.status(); lag = g - st["g"]
            if lag > 0.08 or abs(st["tG"]) > 150: held = True; grip(st["g"] + 0.04); break
        print("grip stall:", held, "g", round(R.status()["g"], 3))
        for z in (zt + 15, -80, -50):
            R.move_xyz(X, Y, z, a3=A3, verbose=False)
    finally:
        R.SAG_CHECK = True
time.sleep(0.5); f1 = grab(); b1 = find(f1, lo=(78, 90, 90), hi=(100, 255, 255), min_area=500)
cv2.imwrite("captures/pf2_after.jpg", f1); st = R.status()
moved = b1 is None or abs(b1[0] - b0[0]) > 25 or abs(b1[1] - b0[1]) > 25
print(f"LIFT CHECK: box px after {b1[:5] if b1 else None} -> {'BOX LEFT ITS SPOT' if moved else 'box still there'}; g {st['g']:.3f} loadG {st['tG']}")
