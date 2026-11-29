import json, time, cv2, numpy as np, roarm as R
X, Y, A3 = 250, -8, 3.0
ROI = (440, 630, 620, 719)            # box region in webcam image (u0,v0,u1,v1)
def grip(g): R.send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.6)
def box_extent(path):
    """left/right/bottom extent (px) of the green box in its search area."""
    im = cv2.imread(path); hsv = cv2.cvtColor(im[600:720, 400:660], cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (60, 80, 60), (95, 255, 255))
    cols = np.where(m.sum(0) > 255 * 8)[0]; rows = np.where(m.sum(1) > 255 * 15)[0]
    if len(cols) == 0: return None
    return np.array([cols.min() + 400, cols.max() + 400, rows.max() + 600], float)
def box_moved(ref, tag):
    p = f"captures/p3_{tag}.jpg"; R.snap(p); e = box_extent(p)
    return (99.0 if e is None else float(np.abs(e - ref).max())), p
ref = box_extent("captures/p3_ref.jpg"); print("ref", ref)
g = 2.2; held = False
while g < 3.12:
    g = round(g + 0.05, 3); grip(g); c = R.status(); lag = g - c["g"]
    print(f"grip {g:.2f} got {c['g']:.3f} lag {lag:+.3f} loadG {c['tG']}")
    if lag > 0.08 or abs(c["tG"]) > 150: held = True; break
if held: grip(round(c["g"] + 0.04, 3))
R.snap("captures/p3_closed.jpg")
with R.grasp_mode(): R.move_xyz(X, Y, -70, a3=A3, verbose=False)
time.sleep(1.0); d, p = box_moved(ref, "lifted"); c = R.status()
print(f"LIFT CHECK: held={held} g={c['g']:.3f} loadG={c['tG']} box-ROI change {d:.1f} (big change = box left its spot)")
with R.grasp_mode(): R.move_xyz(X, Y, -89, a3=A3, verbose=False)
grip(2.2); time.sleep(0.5)
R.move_xyz(X, Y, 20, a3=A3, verbose=False); grip(3.1); R.snap("captures/p3_after.jpg"); print("done")
