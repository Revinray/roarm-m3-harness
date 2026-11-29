"""Pick the standing box: fixed jaw beside the near x-face, jaws close along x (roll -1.5), closed-loop descent, camera lift check."""
import sys, time, cv2, roarm as R
from find_color import find
X, Y, Z, ROLL, A3 = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), 3.0
def grab(cam=4):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); return f
def boxbb(): b = find(grab(), lo=(78, 90, 90), hi=(100, 255, 255), min_area=800); return b
def grip(g): R.send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.5)
b0 = boxbb(); print("box bbox before", b0[:5] if b0 else None)
R.move_xyz(X, Y, -20, a3=A3, verbose=False)
R.send({"T": 101, "joint": 5, "rad": ROLL, "spd": 0, "acc": 10}, wait=1.5); grip(1.9)
import contextlib
@contextlib.contextmanager
def final():
    with R.grasp_mode():
        R.SAG_CHECK = False
        try: yield
        finally: R.SAG_CHECK = True
for z in (-35, -50):
    c = R.move_xyz(X, Y, z, a3=A3, verbose=False, tol=1.5); print(f"  z={z}: at ({c['x']:.1f},{c['y']:.1f},{c['z']:.1f})")
with final():
    c = R.move_xyz(X, Y, Z, a3=A3, verbose=False, tol=1.5); print(f"  z={Z}: at ({c['x']:.1f},{c['y']:.1f},{c['z']:.1f})")
bm = boxbb(); print("box bbox at grasp height", bm[:5] if bm else None)
if b0 and bm and (abs(bm[0] - b0[0]) > 15 or abs(bm[1] - b0[1]) > 15 or abs(bm[2]-b0[2]) > 20):
    print("BOX DISTURBED during descent -> abort"); R.move_xyz(X, Y, 0, a3=A3, verbose=False); sys.exit(2)
g = 1.9; held = False
while g < 3.12:
    g += 0.05; grip(g); st = R.status(); lag = g - st["g"]
    if lag > 0.08 or abs(st["tG"]) > 150: held = True; grip(st["g"] + 0.04); break
print("grip stall:", held, "g", round(R.status()["g"], 3))
with final():
    c = R.move_xyz(X, Y, Z + 40, a3=A3, verbose=False)
time.sleep(0.6)
b1 = boxbb(); st = R.status(); cv2.imwrite("captures/stand_lifted.jpg", grab())
up = (b0 is not None and b1 is not None and (b0[1] - b1[1]) > 25)
print(f"LIFT CHECK: bbox before {b0[:4] if b0 else None} after {b1[:4] if b1 else None} -> {'LIFTED!' if up else 'not lifted'}; g {st['g']:.3f} loadG {st['tG']}")
