"""Low multi-cam calibration: tip at spread poses incl. near the table; grab cams 2,3,4 closed & open; diff locates jaw."""
import json, cv2, kin, numpy as np, roarm as R
CAMS = [2, 3, 4]
targets = [(250,40,-80),(300,0,-60),(220,120,-70),(280,90,-20),(200,40,-40),(320,-60,-70),(260,-120,-60),(230,-20,20),(300,60,40),(200,100,0),(280,-40,-90),(240,60,-95)]
def grab(cam):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); return f
def grip(g): R.send({"T": 101, "joint": 6, "rad": g, "spd": 0, "acc": 10}, wait=1.0)
rows = []
for i, t in enumerate(targets):
    c = None
    for a3 in (3.0, 2.8, 2.6, 2.2, 1.75):
        try: q = kin.ik(*t, a3); R.check_pose(q)
        except (ValueError, R.SafetyError): continue
        try: c = R.move_xyz(*t, a3=a3, verbose=False); break
        except R.SafetyError: continue
    if c is None: print(t, "infeasible"); continue
    closed = {cam: grab(cam) for cam in CAMS}; grip(2.0); opened = {cam: grab(cam) for cam in CAMS}; grip(3.1)
    rec = {"i": i, "xyz": [round(c[k], 1) for k in "xyz"], "diff": {}}
    for cam in CAMS:
        cv2.imwrite(f"captures/mcal2/p{i}_cam{cam}.jpg", closed[cam])
        d = cv2.absdiff(cv2.cvtColor(closed[cam], cv2.COLOR_BGR2GRAY), cv2.cvtColor(opened[cam], cv2.COLOR_BGR2GRAY))
        m = (cv2.GaussianBlur(d, (9, 9), 0) > 30).astype(np.uint8)
        ys, xs = np.nonzero(m)
        rec["diff"][cam] = None if len(xs) < 200 else [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
    rows.append(rec); print(i, rec["xyz"], rec["diff"])
json.dump(rows, open("logs/mcal2_points.json", "w"), indent=1)
