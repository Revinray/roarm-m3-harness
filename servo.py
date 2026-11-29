"""Wrist-cam visual servo: centre the teal box in cam 1 by moving the tip in x/y at fixed z & tool angle."""
import sys, json, cv2, numpy as np, roarm as R
from find_color import find
import os
Z, A3 = -14.0, 2.6
def grab():
    cap = cv2.VideoCapture(1, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); return f
def box_px():
    f = grab(); b = find(f, min_area=1500)
    return (None if b is None else np.array(b[5])), f
def go(x, y):
    with R.grasp_mode(): return R.move_xyz(x, y, Z, a3=A3, verbose=False)
x, y = float(sys.argv[1]), float(sys.argv[2])
target = np.array([float(sys.argv[3]), float(sys.argv[4])]) if len(sys.argv) > 4 else np.array([640.0, 360.0])
c = go(x, y); p0, _ = box_px(); print("start", (round(c['x']), round(c['y'])), "box px", p0)
if p0 is None: sys.exit("box not visible at start")
# estimate image Jacobian with two 20 mm moves
c = go(x - 20, y); p1, _ = box_px(); c = go(x, y + 20); p2, _ = box_px(); go(x, y)
J = np.column_stack([(p1 - p0) / -20.0, (p2 - p0) / 20.0])     # px per mm for (dx, dy)
print("J (px/mm):", np.round(J, 2).tolist())
for it in range(8):
    p, f = box_px()
    if p is None: print("lost box"); break
    err = target - p; print(f"it {it}: tip ({x:.0f},{y:.0f}) box px {np.round(p).tolist()} err {np.round(err).tolist()}")
    if np.linalg.norm(err) < 12: break
    d = np.linalg.lstsq(J, err, rcond=None)[0]
    n = np.linalg.norm(d)
    if n > 30: d *= 30 / n
    x, y = x + d[0], y + d[1]
    try: go(x, y)
    except R.SafetyError as e: print("refused:", e); break
cv2.imwrite("captures/cams/servo_final.jpg", f)
json.dump({"tip": [x, y, Z], "a3": A3, "J": J.tolist(), "box_px": None if p is None else p.tolist()}, open("logs/servo_last.json", "w"))
print("FINAL tip", round(x, 1), round(y, 1))
