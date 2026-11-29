"""Multi-camera calibration capture: tip to spread 3D poses, grab cams 2,3,4 at each."""
import json, cv2, kin, roarm as R
CAMS = [2, 3, 4]
targets = [(250,0,120),(200,-120,100),(200,120,100),(160,0,200),(240,-60,220),(240,60,220),
           (180,-60,90),(180,60,90),(250,-100,160),(250,100,160),(150,-100,250),(150,100,250)]
rows = []
for i, t in enumerate(targets):
    c = None
    for a3 in (1.75, 2.2, 2.6, 1.45, 3.0):
        try: q = kin.ik(*t, a3); R.check_pose(q)
        except (ValueError, R.SafetyError): continue
        try: c = R.move_xyz(*t, a3=a3, verbose=False); break
        except R.SafetyError: continue
    if c is None: print(t, "infeasible"); continue
    imgs = {}
    for cam in CAMS:
        cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
        for _ in range(8): ok, f = cap.read()
        cap.release(); p = f"captures/mcal/p{i}_cam{cam}.jpg"; cv2.imwrite(p, f); imgs[cam] = p
    rows.append({"i": i, "xyz": [round(c[k], 1) for k in "xyz"], "imgs": imgs})
    print(i, rows[-1]["xyz"])
json.dump(rows, open("logs/mcal_points.json", "w"), indent=1)
