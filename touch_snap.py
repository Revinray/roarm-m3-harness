"""Touch the table at spots, hold lightly at contact, snapshot cams 2,3,4 -> ground-truth pixel/table pairs."""
import json, sys, cv2, kin, roarm as R
from probe_table import probe
CAMS = [2, 3, 4]
def grab(cam):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); return f
spots = [tuple(map(float, a.split(","))) for a in sys.argv[1:]]
rows = []
for i, (x, y) in enumerate(spots):
    got = {}
    def snap(c, i=i):
        got["c"] = c
        for cam in CAMS: cv2.imwrite(f"captures/touch/t{i}_cam{cam}.jpg", grab(cam))
    a3 = None
    for cand in (3.0, 2.9, 2.8, 2.7, 2.6):
        try:
            for zz in range(-60, -130, -4): R.check_joints(kin.ik(x, y, zz, cand))
            a3 = cand; break
        except Exception: pass
    if a3 is None: print(x, y, "no feasible tool angle"); continue
    cz = probe(x, y, a3=a3, z0=-60, on_contact=snap)
    if cz is None: print(x, y, "no contact"); continue
    c = got["c"]; rows.append({"i": i, "table_xyz": [round(c["x"], 1), round(c["y"], 1), round(cz, 1)]}); print(i, rows[-1])
json.dump(rows, open("logs/touch_snap.json", "w"), indent=1)
