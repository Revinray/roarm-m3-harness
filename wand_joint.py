"""Joint refit: ONE tag offset v shared by all cameras (same physical tag), one homography per camera."""
import json, math
import numpy as np, cv2, cubes
rec = json.load(open("logs/cube_wand.json")); OFF = 32 / math.sqrt(2) + 3.0; TAG, FIRST_K = 8, 5
data = {}
for cam in ("back", "front"):
    pts = []
    for i, r in enumerate(rec):
        im = cv2.imread(f"captures/cubes/wand_{FIRST_K + i}_{cam}.jpg")
        cs, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
        for cc, t in zip(cs if ids is not None else [], ids.ravel() if ids is not None else []):
            if int(t) == TAG:
                c = np.array(r["centre"]); u = c / np.linalg.norm(c); tip = c - OFF * u
                pts.append((cc.reshape(4, 2).mean(0), tip, math.atan2(tip[1], tip[0])))
    data[cam] = pts
def fit(cam, vr, vt):
    pts = data[cam]; src = np.array([p[0] for p in pts])
    dst = np.array([tip + np.array([math.cos(b) * vr - math.sin(b) * vt, math.sin(b) * vr + math.cos(b) * vt]) for _, tip, b in pts])
    H, _ = cv2.findHomography(src, dst, 0)
    e = np.linalg.norm(cv2.perspectiveTransform(src[:, None], H)[:, 0] - dst, axis=1)
    return H, e
best = None
for vr in np.arange(-20, 30.1, 1.0):
    for vt in np.arange(0, 45.1, 1.0):
        es = [fit(c, vr, vt)[1] for c in data]
        tot = float(np.sqrt(np.mean(np.concatenate(es) ** 2)))
        if best is None or tot < best[0]: best = (tot, vr, vt)
tot, vr, vt = best
out = {"tag": TAG, "v_tip_to_tag": [vr, vt], "rms_mm": round(tot, 2)}
cams = json.load(open("cameras.json"))
for c in data:
    H, e = fit(c, vr, vt)
    out[c] = {"idx": cams[c], "H_px_to_xy_tagplane": H.tolist(), "rms_mm": round(float(np.sqrt((e ** 2).mean())), 2), "n": len(e)}
    print(c, "n", len(e), "rms", out[c]["rms_mm"], np.round(e, 1).tolist())
print("shared v", vr, vt, "total rms", round(tot, 2))
json.dump(out, open("logs/cube_tag_homography.json", "w"), indent=1)
