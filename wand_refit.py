"""Refit logs/cube_wand.json: the seen tag sits at a fixed offset v (radial, tangential) from the TIP in the tool's
radial frame (the held cube turns with the base). Grid-search v, least-squares homography pixel -> tag table xy."""
import json, math, sys
import numpy as np, cv2
rec = json.load(open("logs/cube_wand.json"))
OFF = 32 / math.sqrt(2) + 3.0
cam = sys.argv[1] if len(sys.argv) > 1 else "back"
TAG = int(sys.argv[2]) if len(sys.argv) > 2 else 8
FIRST_K = int(sys.argv[3]) if len(sys.argv) > 3 else 5          # rec[i] was shot at grid index FIRST_K + i (earlier ones skipped)
import cubes
pts = []
for i, r in enumerate(rec):
    im = cv2.imread(f"captures/cubes/wand_{FIRST_K + i}_{cam}.jpg")
    cs, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
    ts = [] if ids is None else [{"u": cc.reshape(4, 2).mean(0).tolist()} for cc, t in zip(cs, ids.ravel()) if int(t) == TAG]
    if not ts: continue
    c = np.array(r["centre"]); u = c / np.linalg.norm(c); tip = c - OFF * u; b = math.atan2(tip[1], tip[0])
    pts.append((np.array(ts[0]["u"]), tip, b))
print("n", len(pts))
best = None
for vr in np.arange(-10, 60.1, 1.0):
    for vt in np.arange(-40, 40.1, 1.0):
        src = np.array([p[0] for p in pts]); dst = []
        for _, tip, b in pts:
            c, s = math.cos(b), math.sin(b); dst.append(tip + np.array([c * vr - s * vt, s * vr + c * vt]))
        dst = np.array(dst)
        H, _ = cv2.findHomography(src, dst, 0)
        if H is None: continue
        e = np.linalg.norm(cv2.perspectiveTransform(src[:, None], H)[:, 0] - dst, axis=1)
        rms = float(np.sqrt((e ** 2).mean()))
        if best is None or rms < best[0]: best = (rms, vr, vt, H, e)
rms, vr, vt, H, e = best
print("v =", vr, vt, "rms mm", round(rms, 2), "per-point", np.round(e, 1).tolist())
json.dump({"cam": cam, "tag": TAG, "H_px_to_xy_tagplane": H.tolist(), "v_tip_to_tag": [vr, vt], "rms_mm": rms, "n": len(pts),
           "note": "tag-centre plane of a cube held at the table; v = tag offset from the tip in the radial frame"},
          open(f"logs/cube_H_{cam}.json", "w"), indent=1)
