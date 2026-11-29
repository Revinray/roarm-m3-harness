"""Find a wrist VIEW offset (back, side) that sees cube `letter` near the image centre. usage: view_search.py x y letter"""
import sys, json, itertools
import numpy as np, cv2
import roarm as R, wrist_calib as W
P = np.array([float(sys.argv[1]), float(sys.argv[2])]); L = sys.argv[3]
st = R.status(); R.seed_last_cmd(st)
best = None
for back, side in [(61, 20), (90, 0), (90, 30), (90, -30), (120, 0), (40, 0), (60, -20), (120, 30), (120, -30), (40, 40), (40, -40)]:
    T = W.view_tip(P, back, side)
    try:
        st, f = W.shoot(*T)
    except R.SafetyError as e:
        print(back, side, "unsafe", e); continue
    o = W.tag_obs(L, f)
    d = None if not o else float(np.hypot(o["u"][0] - 640, o["u"][1] - 360))
    print(back, side, [round(st[k]) for k in "xyz"], o and [round(v) for v in o["u"]], d and round(d), flush=True)
    if o and (best is None or d < best[0]):
        best = (d, back, side); cv2.imwrite(f"captures/cubes/vs_{back}_{side}.jpg", f)
    if d is not None and d < 150:
        break
print(json.dumps({"best": best}))
