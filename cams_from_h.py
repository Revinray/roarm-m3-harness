"""Camera 3D centres from the venue tag-plane homographies (logs/cube_tag_homography.json): project a grid of table
points (tag plane = table + 16 mm) into each camera with H^-1, then solvePnP with a guessed pinhole K -> centre C.
Updates cameras_3d.json (source 'homography'), drops cameras that no longer exist (cameras.json)."""
import json, time
import numpy as np, cv2
import roarm as R
cfg = json.load(open("logs/cube_tag_homography.json")); c3 = json.load(open("cameras_3d.json")); cams = json.load(open("cameras.json"))
for name in list(c3):
    if not name.startswith("_") and name not in cams:
        c3.pop(name)
out = {}
for name in ("front", "back"):
    if name not in cfg:
        continue
    G = np.linalg.inv(np.array(cfg[name]["H_px_to_xy_tagplane"]))
    xy = np.array([(x, y) for x in np.linspace(140, 280, 6) for y in np.linspace(-200, 200, 6)], float)
    uv = cv2.perspectiveTransform(xy[:, None], G)[:, 0]
    obj = np.array([(x, y, R.table_z(x, y) + 16.0) for x, y in xy], float)
    best = None
    for f in (800, 900, 1000, 1100, 1200, 1400):                      # pick the focal length that fits best
        K = np.array([[f, 0, 640], [0, f, 360], [0, 0, 1]], float)
        ok, rv, tv = cv2.solvePnP(obj, uv, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        pr, _ = cv2.projectPoints(obj, rv, tv, K, None)
        e = float(np.sqrt(((pr[:, 0] - uv) ** 2).sum(1).mean()))
        if best is None or e < best[0]:
            best = (e, f, rv, tv)
    e, f, rv, tv = best
    Rm, _ = cv2.Rodrigues(rv); C = (-Rm.T @ tv).ravel(); axis = Rm.T @ np.array([0, 0, 1.0])
    zp = R.table_z(C[0], C[1]) + 16.0
    if C[2] < zp:                                  # planar target: mirror solution below the table -> reflect it up
        C[2] = 2 * zp - C[2]; axis[2] = -axis[2]
    c3[name] = {**c3.get(name, {}), "C_mm": [round(float(v), 1) for v in C], "axis": [round(float(v), 3) for v in axis],
                "f_px": f, "rms_px": round(e, 2), "model": "pnp_from_homography", "source": "homography",
                "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    c3[name].pop("pointing", None)
    out[name] = c3[name]["C_mm"]
    print(name, "C", c3[name]["C_mm"], "f", f, "rms px", round(e, 2))
json.dump(c3, open("cameras_3d.json", "w"), indent=1)
