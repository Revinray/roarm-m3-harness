"""ArUco cube perception (print/cube_A..C: 32 mm cubes, DICT_4X4_50, 24 mm tags, IDs A 0-5, B 6-11, C 12-17;
face order +X,-X,+Y,-Y,+Z,-Z).

For every camera with a table homography (logs/homography.json) and a 3D centre (cameras_3d.json):
  * each tag is tested as a TOP face (all corners 32 mm up) and as a SIDE face (bottom edge 4 mm up, top edge 28 mm);
    each hypothesis projects the corners through the table homography, then corrects each point for its height
    using the camera centre (a point h mm up projects farther from the camera than its true footprint).
    The hypothesis whose corrected edge lengths are closest to 24 mm wins.
  * top face  -> cube centre = tag centre, yaw from the tag edges.
    side face -> centre = bottom-edge midpoint + 16 mm along the face normal away from the camera, yaw from that edge.
  * yaw is reported mod 90 deg in (-45, 45]: the direction of a face normal in the arm frame.
All tags of one cube are averaged. Returns arm-frame mm.

CLI:  python cubes.py [camera ...]    (default: every calibrated table camera)
"""
import json, math, os, sys
import numpy as np, cv2

HERE = os.path.dirname(os.path.abspath(__file__))
CUBE_MM, TAG_MM, MARGIN_MM = 32.0, 24.0, 4.0
NAMES = "ABC"
_DET = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())


def _cams():
    cams = json.load(open(os.path.join(HERE, "cameras.json")))
    hom = json.load(open(os.path.join(HERE, "logs", "homography.json")))
    c3 = json.load(open(os.path.join(HERE, "cameras_3d.json")))
    out = {}
    for name, idx in cams.items():
        if name.startswith("_") or name == "wrist" or "not for the table" in cams.get("_desc", {}).get(name, ""):
            continue
        h, c = hom.get(str(idx)), c3.get(name)
        if h:
            # no 3D centre (e.g. a new overhead camera): C is estimated per image from the top-tag size (see detect_image)
            out[name] = {"idx": idx, "Hi": np.linalg.inv(np.array(h["H_table_to_px"])),
                         "C": np.array(c["C_mm"], float) if c else None}
    return out


def _table_z(x, y):
    sys.path.insert(0, HERE)
    import roarm
    z = roarm.table_z(x, y)
    return -110.0 if z is None else z


def _ground(cam, uv, h):
    """Footprint (x,y) of a point h mm above the table seen at pixel uv."""
    g = cv2.perspectiveTransform(np.array([[uv]], float), cam["Hi"])[0, 0]
    C = cam["C"]; hc = C[2] - _table_z(*g)                      # camera height above the table there
    if hc <= h + 5:                                             # camera at/below the point: no valid correction
        return g
    return C[:2] + (g - C[:2]) * (hc - h) / hc


def _fold(a):
    """angle (rad) -> deg mod 90 in (-45, 45]"""
    d = math.degrees(a) % 90.0
    return d - 90.0 if d > 45.0 else d


def _tag_estimate(cam, corners):
    c = corners.reshape(4, 2)
    # top hypothesis
    top = np.array([_ground(cam, p, CUBE_MM) for p in c])
    e_top = np.linalg.norm(np.roll(top, -1, 0) - top, axis=1)
    r_top = float(np.abs(e_top - TAG_MM).mean())
    # side hypothesis: the two corners lowest in the image are the bottom edge
    order = np.argsort(-c[:, 1]); b = c[order[:2]]; t = c[order[2:]]
    bot = np.array([_ground(cam, p, MARGIN_MM) for p in b])
    r_side = abs(float(np.linalg.norm(bot[1] - bot[0])) - TAG_MM)
    if r_top <= r_side:
        ctr = top.mean(0); e = top[1] - top[0]
        return {"face": "top", "xy": ctr, "yaw": _fold(math.atan2(e[1], e[0])), "resid": r_top}
    m = bot.mean(0); e = bot[1] - bot[0]
    n = np.array([-e[1], e[0]]); n /= np.linalg.norm(n) + 1e-9
    if np.dot(n, m - cam["C"][:2]) < 0:                         # normal points away from the camera (into the cube)
        n = -n
    ctr = m + n * CUBE_MM / 2
    return {"face": "side", "xy": ctr, "yaw": _fold(math.atan2(n[1], n[0])), "resid": r_side}


def _circ_mean90(ds):
    a = np.radians(np.array(ds) * 4)                            # 90-deg periodic -> 360
    return _fold(math.atan2(np.sin(a).mean(), np.cos(a).mean()) / 4)


def _estimate_overhead_C(cam, corners, shape):
    """Camera assumed to look straight down: nadir = footprint of the image centre. Height from tag magnification:
    a 24 mm top tag (32 mm up) measures s0 mm on the table plane -> s0/24 = Hc/(Hc-32)."""
    hs = []
    for cc in corners:
        g = np.array([cv2.perspectiveTransform(np.array([[p]], float), cam["Hi"])[0, 0] for p in cc.reshape(4, 2)])
        s0 = float(np.linalg.norm(np.roll(g, -1, 0) - g, axis=1).mean()); r = s0 / TAG_MM
        if 1.02 < r < 2.0:
            hs.append(CUBE_MM * r / (r - 1))
    nad = cv2.perspectiveTransform(np.array([[[shape[1] / 2, shape[0] / 2]]], float), cam["Hi"])[0, 0]
    hc = float(np.median(hs)) if hs else 600.0
    return np.array([nad[0], nad[1], _table_z(*nad) + hc])


def detect_image(img, cam):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    corners, ids, _ = _DET.detectMarkers(gray)
    tags = []
    if ids is None:
        return tags
    if cam.get("C") is None:
        cam = {**cam, "C": _estimate_overhead_C(cam, corners, gray.shape)}
    for cc, i in zip(corners, ids.ravel()):
        i = int(i)
        if i >= 6 * len(NAMES):
            continue
        est = _tag_estimate(cam, cc)
        area = float(cv2.contourArea(cc.reshape(4, 2).astype(np.float32)))
        tags.append({"id": i, "cube": NAMES[i // 6], "face_id": i % 6, "px": [round(float(v)) for v in cc[0].mean(0)],
                     "area_px": round(area), **est})
    return tags


def fuse(tags):
    cubes = {}
    for t in tags:
        cubes.setdefault(t["cube"], []).append(t)
    out = {}
    for k, ts in sorted(cubes.items()):
        # weight: big (face-on) tags with consistent 24 mm edges; then drop tags > 20 mm from the weighted median
        w = np.array([t["area_px"] / (1.0 + t["resid"]) ** 2 for t in ts])
        P = np.array([t["xy"] for t in ts], float)
        med = np.array([np.median(P[:, 0]), np.median(P[:, 1])]) if len(ts) > 2 else P[np.argmax(w)]
        keep = np.linalg.norm(P - med, axis=1) < 20.0
        ts = [t for t, k in zip(ts, keep) if k]; w = w[keep]; P = P[keep]
        xy = (P * w[:, None]).sum(0) / w.sum()
        tops = [t for t in ts if t["face"] == "top"]
        out[k] = {"xy_mm": [round(float(xy[0]), 1), round(float(xy[1]), 1)],
                  "radius_mm": round(float(np.hypot(*xy)), 1),
                  "yaw_deg": round(_circ_mean90([t["yaw"] for t in sorted(ts, key=lambda t: -t["area_px"])[:1]]), 1),
                  "yaw_note": "coarse (fixed camera); use the wrist camera for grasp yaw",
                  "top_tag": tops[0]["id"] if tops else None,
                  "n_tags": len(ts),
                  "spread_mm": round(float(max(np.linalg.norm(np.array(t["xy"]) - xy) for t in ts)), 1),
                  "cameras": sorted({t.get("camera") for t in ts if t.get("camera")})}
    return out


def preferred_cams():
    """Overhead camera if calibrated (flat top tags, best accuracy), else the low front camera.
    (Ignored when logs/cube_tag_homography.json exists: find_cubes then fuses every camera in it.)"""
    if os.path.exists(TAG_H):
        return None
    cams = _cams()
    return ["top"] if "top" in cams else ["front"]


def grab(idx, n=10):
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    ok, f = False, None
    for _ in range(n):
        ok, f = cap.read()
    cap.release()
    return f if ok else None


TAG_H = os.path.join(HERE, "logs", "cube_tag_homography.json")


def find_cubes_tagplane(cameras=None, images=None, save_dir=None):
    """Venue method (cube_wand.py + wand_joint.py): homography pixel -> table xy of a SIDE-tag centre, fitted with a held
    cube (0.86 mm rms, back+front). Per cube: the lowest tag in the image (the side face toward the camera), mapped,
    then 16 mm away from the camera. Cameras are fused by averaging."""
    cfg = json.load(open(TAG_H))
    use = [c for c in (cameras or [k for k in cfg if isinstance(cfg[k], dict)]) if c in cfg]
    per, paths = {}, {}
    for cam in use:
        H = np.array(cfg[cam]["H_px_to_xy_tagplane"])
        img = images.get(cam) if images else grab(cfg[cam]["idx"])
        if img is None:
            continue
        cs, ids, _ = _DET.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if ids is None:
            continue
        best = {}
        for cc, i in zip(cs, ids.ravel()):
            i = int(i)
            if i >= 6 * len(NAMES):
                continue
            p = cc.reshape(4, 2); u = p.mean(0)
            if NAMES[i // 6] not in best or u[1] > best[NAMES[i // 6]][1][1]:
                best[NAMES[i // 6]] = (i, u, p)
        for k, (i, u, p) in best.items():
            m = lambda q: cv2.perspectiveTransform(np.array([[q]], float), H)[0, 0]
            f = m(u); away = m(u - np.array([0, 30.0])) - f; away /= np.linalg.norm(away) + 1e-9
            c = f + away * CUBE_MM / 2
            e = m(p[1]) - m(p[0])
            per.setdefault(k, []).append({"cam": cam, "xy": c, "tag": i, "yaw": _fold(math.atan2(e[1], e[0]))})
        if save_dir:
            os.makedirs(save_dir, exist_ok=True); pth = os.path.join(save_dir, f"cubes_{cam}.jpg"); cv2.imwrite(pth, img); paths[cam] = pth
    cubes_out = {}
    for k, obs in sorted(per.items()):
        xy = np.mean([o["xy"] for o in obs], axis=0)
        cubes_out[k] = {"xy_mm": [round(float(xy[0]), 1), round(float(xy[1]), 1)], "radius_mm": round(float(np.hypot(*xy)), 1),
                        "yaw_deg": round(obs[0]["yaw"], 1), "cameras": [o["cam"] for o in obs],
                        "spread_mm": round(float(max(np.linalg.norm(o["xy"] - xy) for o in obs)), 1), "n_tags": len(obs),
                        "per_camera": {o["cam"]: [round(float(v), 1) for v in o["xy"]] for o in obs}}
    return {"cubes": cubes_out, "tags": [], "paths": paths, "method": "tagplane"}


def find_cubes(cameras=None, images=None, save_dir=None):
    if os.path.exists(TAG_H):
        return find_cubes_tagplane(None, images, save_dir)
    """{'cubes': {A: {...}}, 'tags': [...], 'paths': {cam: jpg}}. `images` = {cam: BGR} to skip capture."""
    cams = _cams()
    use = [c for c in (cameras or cams) if c in cams]
    tags, paths = [], {}
    for name in use:
        img = images.get(name) if images else grab(cams[name]["idx"])
        if img is None:
            continue
        ts = detect_image(img, cams[name])
        for t in ts:
            t["camera"] = name
        tags += ts
        if save_dir:
            os.makedirs(save_dir, exist_ok=True)
            vis = img.copy()
            for t in ts:
                cv2.putText(vis, f"{t['cube']}{t['face_id']} {t['face'][0]}", tuple(t["px"]), 0, 0.8, (0, 0, 255), 2)
            p = os.path.join(save_dir, f"cubes_{name}.jpg"); cv2.imwrite(p, vis); paths[name] = p
    for t in tags:
        t["xy"] = [round(float(v), 1) for v in t["xy"]]; t["yaw"] = round(t["yaw"], 1); t["resid"] = round(t["resid"], 1)
    return {"cubes": fuse(tags), "tags": tags, "paths": paths}


if __name__ == "__main__":
    r = find_cubes(sys.argv[1:] or None, save_dir=os.path.join(HERE, "captures", "cubes"))
    print(json.dumps(r["cubes"], indent=1))
    for t in r["tags"]:
        print(t)
