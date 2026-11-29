"""Scene memory: where and how each object sat when a pose was taught, checked before and after acting.

Importable from Windows Python (skills.py) and WSL Python. The core is stdlib only; the heavy models live in
the WSL perception server (perception/server.py, http://127.0.0.1:8770). `map` uses cv2 for the PNG if present.

Reaching the server from Windows: WSL localhost forwarding works, so urllib to http://127.0.0.1:8770 is used
(use 127.0.0.1, not "localhost": the latter tries IPv6 first and costs ~2 s). If that fails on Windows, the
call falls back to `wsl.exe -e curl ...`. Override with env SCENE_PERCEPTION_URL.

    snapshot({"front": path, ...}, objects=[...], name=None) -> scene dict (saved to logs/scenes/<name>.json)
    compare(ref, now, tol_px=15, tol_deg=12)                 -> {"same", "per_object", "reasons"}
    object_moved_or_lifted(ref, now)                          -> {"moved", "per_object", "reasons"}
    object_near(now, xy_mm, radius_mm=60)                     -> is the object's cam-4 footprint near table xy?

CLI (WSL: perception/.venv/bin/python scene.py ...):
    scene.py snap NAME front=img [side=img back=img]     snapshot + save
    scene.py compare REF.json NOW.json
    scene.py map [front_image]                           -> captures/scene_map.png + logs/scene_map.json
"""
import json, math, os, subprocess, sys, time, urllib.error, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
SCENES = os.path.join(HERE, "logs", "scenes")
HOMOG = os.path.join(HERE, "logs", "homography.json")
URL = os.environ.get("SCENE_PERCEPTION_URL", "http://127.0.0.1:8770")
CAMERA_IDX = {"wrist": 1, "side": 2, "back": 3, "front": 4}      # fallback; cameras.json (./bootstrap cameras) wins
try:
    _cj = json.load(open(os.path.join(HERE, "cameras.json")))
    _cj = {k: v for k, v in _cj.items() if not k.startswith("_") and isinstance(v, int)}
    if _cj:
        CAMERA_IDX = _cj
except Exception:
    pass
DEFAULT_OBJECTS = ["teal mints box"]
VISIBLE_SCORE = 0.40        # Grounding DINO happily returns 0.2-0.35 junk (gripper, curtain) when the object is gone
MAP_QUERIES = ["teal mints box", "laptop", "webcam on tripod", "dock", "cable"]
WIN = os.name == "nt"


class PerceptionDown(RuntimeError):
    pass


# ---------------------------------------------------------------- transport
def _http(method, path, body=None, timeout=20.0):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(URL + path, data=data, method=method, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as e:              # server answered with an error payload
        try:
            return json.loads(e.read().decode())
        except Exception:
            return {"ok": False, "error": f"HTTP {e.code}"}
    except (urllib.error.URLError, OSError) as e:
        if not WIN:
            raise PerceptionDown(f"perception server unreachable at {URL}: {e}")
    # Windows fallback: run curl inside WSL, where 127.0.0.1:8770 is always the server
    cmd = ["wsl.exe", "-e", "curl", "-s", "-m", str(int(timeout)), "-H", "Content-Type: application/json"]
    if body is not None:
        cmd += ["--data-binary", "@-"]
    try:
        out = subprocess.run(cmd + ["http://127.0.0.1:8770" + path], input=data, capture_output=True,
                             timeout=timeout + 10)
        return json.loads(out.stdout.decode())
    except Exception as e:
        raise PerceptionDown(f"perception server unreachable (urllib and wsl.exe curl): {e}")


def available(timeout=3.0):
    """True if the perception server answers /health with models loaded."""
    try:
        h = _http("GET", "/health", timeout=timeout)
        return bool(h.get("ok"))
    except Exception:
        return False


def _posix(path):
    """UNC \\\\wsl.localhost\\Ubuntu\\home\\... -> /home/...; leaves posix paths alone."""
    p = str(path).replace("\\", "/")
    low = p.lower()
    for pre in ("//wsl.localhost/", "//wsl$/"):
        if low.startswith(pre):
            return "/" + p[len(pre):].split("/", 1)[1]
    return p


def _abs(path):
    """Relative paths mean nothing to the server process: resolve them here."""
    p = str(path)
    return os.path.abspath(p) if not os.path.isabs(p) and not p.startswith("\\\\") and os.path.exists(p) else p


def detect(image_path, queries, score_thr=0.15):
    image_path = _abs(image_path)
    r = _http("POST", "/detect", {"image_path": image_path, "queries": list(queries), "score_thr": score_thr})
    if not r.get("ok"):
        raise RuntimeError(f"detect failed: {r.get('error')}")
    return r["detections"]


def segment(image_path, bbox):
    image_path = _abs(image_path)
    r = _http("POST", "/segment", {"image_path": image_path, "bbox": list(bbox)})
    if not r.get("ok"):
        raise RuntimeError(f"segment failed: {r.get('error')}")
    return r


# ---------------------------------------------------------------- geometry helpers (stdlib)
def _poly_centroid(poly):
    if len(poly) < 3:
        return None
    a = cx = cy = 0.0
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        c = x0 * y1 - x1 * y0
        a += c; cx += (x0 + x1) * c; cy += (y0 + y1) * c
    if abs(a) < 1e-6:
        return None
    return [round(cx / (3 * a), 1), round(cy / (3 * a), 1)]


def _load_H(cam="4"):
    try:
        return json.load(open(HOMOG))[str(cam)]["H_table_to_px"]
    except Exception:
        return None


def _inv3(m):
    (a, b, c), (d, e, f), (g, h, i) = m
    A, B, C = e * i - f * h, -(d * i - f * g), d * h - e * g
    det = a * A + b * B + c * C
    return [[A / det, -(b * i - c * h) / det, (b * f - c * e) / det],
            [B / det, (a * i - c * g) / det, -(a * f - c * d) / det],
            [C / det, -(a * h - b * g) / det, (a * e - b * d) / det]]


def _apply(H, x, y):
    u, v, w = (H[r][0] * x + H[r][1] * y + H[r][2] for r in range(3))
    return None if w <= 1e-9 else (u / w, v / w)       # w<=0: point is above the horizon / behind the camera


def px_to_table(u, v, cam="4"):
    """Pixel -> table-plane (x, y) mm in the arm frame (rough, ~10 px fit error; only cam 4 is calibrated)."""
    H = _load_H(cam)
    if H is None:
        return None
    p = _apply(_inv3(H), u, v)
    return None if p is None else [round(p[0], 1), round(p[1], 1)]


def table_to_px(x, y, cam="4"):
    H = _load_H(cam)
    p = None if H is None else _apply(H, x, y)
    return None if p is None else [round(p[0], 1), round(p[1], 1)]


def _cam_key(cam):
    """'front' / 4 / '4' -> homography key '4' when calibrated, else None."""
    idx = CAMERA_IDX.get(cam, cam)
    return str(idx) if _load_H(str(idx)) is not None else None


def _angle_diff(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


# ---------------------------------------------------------------- 1. snapshot
def observe(image_path, obj, score_thr=VISIBLE_SCORE, cam=None, keep_polygon=False):
    """Best detection of `obj` in one image, segmented. Returns a JSON-able record (visible False if none)."""
    dets = [d for d in detect(image_path, [obj], score_thr=0.15) if d["label"] == obj]
    rec = {"visible": False, "image": image_path, "best_score": round(dets[0]["score"], 3) if dets else 0.0}
    if not dets or dets[0]["score"] < score_thr:
        return rec
    d = dets[0]
    bb = [round(v, 1) for v in d["bbox_xyxy"]]
    seg = segment(image_path, bb)
    rect = seg["min_area_rect"]
    cen = _poly_centroid(seg.get("polygon") or []) or rect["center_px"]
    L, S = rect["size_px"]
    rec.update({"visible": True, "score": round(d["score"], 3), "bbox": bb, "centroid_px": cen,
                "area": int(seg["area"]), "angle_deg": rect["angle_deg"], "rect_size_px": rect["size_px"],
                "aspect": round(L / S, 2) if S else None, "bottom_px": [round((bb[0] + bb[2]) / 2, 1), bb[3]],
                "mask": seg.get("mask_png_path")})
    hk = _cam_key(cam) if cam is not None else None
    if hk:                                        # contact point with the table: bottom-centre of the bbox
        rec["table_xy_mm"] = px_to_table(*rec["bottom_px"], cam=hk)
    if keep_polygon:
        rec["polygon"] = seg.get("polygon")
    return rec


def snapshot(image_paths, objects=None, name=None, score_thr=VISIBLE_SCORE):
    """For each camera image, detect + segment each object. Raises PerceptionDown if the server is down."""
    objects = list(objects or DEFAULT_OBJECTS)
    t0 = time.time()
    scene = {"timestamp": time.strftime("%F %T"), "objects": objects, "cameras": {}, "per_object": {}}
    for cam, path in image_paths.items():
        if not path:
            continue
        scene["cameras"][cam] = path
        for obj in objects:
            scene["per_object"].setdefault(obj, {})[cam] = observe(path, obj, score_thr=score_thr, cam=cam)
    scene["elapsed_s"] = round(time.time() - t0, 2)
    if name:
        scene["name"] = name
        os.makedirs(SCENES, exist_ok=True)
        p = os.path.join(SCENES, f"{name}.json")
        json.dump(scene, open(p, "w"), indent=1)
        scene["saved"] = p
    return scene


# ---------------------------------------------------------------- 2. compare
def compare(ref, now, tol_px=15, tol_deg=12, area_ratio=(0.7, 1.43), aspect_ratio=1.4):
    """Same scene? Per object per camera: centroid shift, angle change, area ratio, mask aspect change
    (tipped over / turned about the vertical), visible/missing. Angle is only judged when both masks are
    elongated (aspect >= 1.3): a near-square mask has no meaningful long axis.
    same=True only if every camera that saw the object in ref still sees it within all tolerances
    (and at least one camera saw it in ref)."""
    per, reasons, same = {}, [], True
    for obj, cams in ref.get("per_object", {}).items():
        out = per[obj] = {}
        seen = 0
        for cam, r in cams.items():
            if not r.get("visible"):
                continue
            n = now.get("per_object", {}).get(obj, {}).get(cam)
            if n is None:
                out[cam] = {"status": "not_checked"}; continue    # camera absent from the new snapshot
            seen += 1
            if not n.get("visible"):
                out[cam] = {"status": "missing", "best_score": n.get("best_score")}
                reasons.append(f"{obj}: missing in {cam} (best score {n.get('best_score')})"); same = False
                continue
            shift = math.dist(r["centroid_px"], n["centroid_px"])
            dang = _angle_diff(r["angle_deg"], n["angle_deg"])
            ar = n["area"] / r["area"] if r["area"] else float("inf")
            row = {"shift_px": round(shift, 1), "dangle_deg": round(dang, 1), "area_ratio": round(ar, 2),
                   "aspect": [r.get("aspect"), n.get("aspect")]}
            bad = []
            if shift > tol_px: bad.append(f"moved {shift:.0f}px")
            a0, a1 = r.get("aspect") or 1.0, n.get("aspect") or 1.0
            if dang > tol_deg and min(a0, a1) >= 1.3: bad.append(f"rotated {dang:.0f}deg")
            if max(a0, a1) / min(a0, a1) > aspect_ratio: bad.append(f"shape {a0:.2f}->{a1:.2f} (tipped/turned)")
            if not area_ratio[0] <= ar <= area_ratio[1]: bad.append(f"area x{ar:.2f}")
            if "table_xy_mm" in r and "table_xy_mm" in n and r["table_xy_mm"] and n["table_xy_mm"]:
                row["table_shift_mm"] = round(math.dist(r["table_xy_mm"], n["table_xy_mm"]), 1)
            row["status"] = "ok" if not bad else "changed"
            out[cam] = row
            if bad:
                same = False; reasons.append(f"{obj}: {cam} " + ", ".join(bad))
        if seen == 0:
            same = False; reasons.append(f"{obj}: no camera in common that saw it in ref")
    return {"same": same, "per_object": per, "reasons": reasons}


def object_moved_or_lifted(ref, now, tol_px=25, rise_px=20):
    """Post-pick confirmation: per camera that saw the object in ref, did it leave its spot (centroid shift),
    disappear, or rise (bbox bottom moved up)? moved=True when a majority of those cameras say so."""
    per, reasons, overall = {}, [], True
    for obj, cams in ref.get("per_object", {}).items():
        out = per[obj] = {}
        votes = total = lifts = 0
        for cam, r in cams.items():
            n = now.get("per_object", {}).get(obj, {}).get(cam)
            if not r.get("visible") or n is None:
                continue
            total += 1
            if not n.get("visible"):
                out[cam] = "gone"; votes += 1; lifts += 1; continue
            shift = math.dist(r["centroid_px"], n["centroid_px"])
            rise = r["bbox"][3] - n["bbox"][3]                   # +: bottom edge moved up the image
            if rise > rise_px:
                out[cam] = f"rose {rise:.0f}px"; votes += 1; lifts += 1
            elif shift > tol_px:
                out[cam] = f"moved {shift:.0f}px"; votes += 1
            else:
                out[cam] = f"still there (shift {shift:.0f}px, rise {rise:.0f}px)"
        ok = total > 0 and votes * 2 > total
        out["_votes"] = f"{votes}/{total}"
        out["_lift_votes"] = f"{lifts}/{total}"
        lifted_ok = total > 0 and lifts * 2 > total       # only gone/rose count as a lift; "moved" alone = pushed
        out["_lifted"] = lifted_ok
        if not ok:
            overall = False; reasons.append(f"{obj}: only {votes}/{total} cameras saw it leave its spot")
    lifted = bool(per) and all(v.get("_lifted") for v in per.values())
    return {"moved": overall, "lifted": lifted, "pushed": overall and not lifted, "per_object": per, "reasons": reasons}


def object_near(now, xy_mm, obj=None, radius_mm=60.0):
    """Is the object's table footprint (cam 4 homography) within radius of table point xy (arm frame, mm)?
    Returns None when no calibrated camera saw it."""
    obj = obj or (now.get("objects") or DEFAULT_OBJECTS)[0]
    for cam, r in now.get("per_object", {}).get(obj, {}).items():
        if r.get("visible") and r.get("table_xy_mm"):
            d = math.dist(r["table_xy_mm"], xy_mm[:2])
            return {"near": d <= radius_mm, "dist_mm": round(d, 1), "seen_at_mm": r["table_xy_mm"], "camera": cam}
    return None


def summary(scene):
    """One line per object/camera, for logs and LLM context."""
    rows = []
    for obj, cams in scene.get("per_object", {}).items():
        for cam, r in cams.items():
            if r.get("visible"):
                rows.append(f"{obj} @{cam}: c={r['centroid_px']} ang={r['angle_deg']} area={r['area']} "
                            f"aspect={r.get('aspect')} score={r['score']}" +
                            (f" table={r['table_xy_mm']}" if r.get("table_xy_mm") else ""))
            else:
                rows.append(f"{obj} @{cam}: not visible (best {r.get('best_score')})")
    return rows


# ---------------------------------------------------------------- 4. rough top-view map
def scene_map(image_path, queries=None, cam="4", out_png=None, out_json=None, score_thr=0.25):
    """Project detections in a front-cam image onto the table plane via the cam-4 homography."""
    queries = list(queries or MAP_QUERIES)
    out_png = out_png or os.path.join(HERE, "captures", "scene_map.png")
    out_json = out_json or os.path.join(HERE, "logs", "scene_map.json")
    H = _load_H(cam)
    if H is None:
        raise RuntimeError(f"no homography for cam {cam} in {HOMOG}")
    dets = []                                       # one query per call: mixed prompts steal labels from each other
    for q in queries:
        dets += [d for d in detect(image_path, [q], score_thr=score_thr) if d["label"] == q][:3]
    dets.sort(key=lambda d: -d["score"])
    items, taken = [], []
    for d in dets:                                  # per-label NMS-ish: drop boxes mostly inside a kept one
        bb = d["bbox_xyxy"]
        if any(_iou(bb, t) > 0.5 for t in taken):
            continue
        if (bb[2] - bb[0]) * (bb[3] - bb[1]) > 0.4 * 1280 * 720:     # whole-frame boxes are detector junk
            continue
        taken.append(bb)
        x1, y1, x2, y2 = bb
        pts = {"left": px_to_table(x1, y2, cam), "centre": px_to_table((x1 + x2) / 2, y2, cam),
               "right": px_to_table(x2, y2, cam)}
        it = {"label": d["label"], "score": round(d["score"], 3), "bbox_px": [round(v, 1) for v in bb],
              "contact_mm": pts["centre"], "bottom_edge_mm": [pts["left"], pts["right"]]}
        c = pts["centre"]
        if c is None or not (-50 <= c[0] <= 600 and -800 <= c[1] <= 400):
            it["note"] = "contact point off the table plane (raised, far or above horizon); not mapped"
        elif not (100 <= c[0] <= 300 and -250 <= c[1] <= 200):
            it["far"] = True                        # outside the touch-calibrated patch: position is a guess
        items.append(it)
    result = {"timestamp": time.strftime("%F %T"), "image": image_path, "camera": cam,
              "frame": "arm base at origin, x forward, y left (mm); table-plane homography, rough (~10 px fit, "
                       "extrapolated outside x 118-209 mm); contact = bottom-centre of each bbox",
              "objects": items}
    try:
        _draw_map(result, out_png)
        result["png"] = out_png
    except ImportError:
        result["png"] = None; result["note"] = "cv2/numpy missing: PNG not drawn"
    json.dump(result, open(out_json, "w"), indent=1)
    result["json"] = out_json
    return result


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def _draw_map(result, path):
    import cv2, numpy as np
    W, Hh, s = 1000, 800, 1.2                      # 1 px = s mm
    ox, oy = 360, 740                               # origin (arm base) in image px; x forward = up, y left = left
    img = np.full((Hh, W, 3), 255, np.uint8)
    P = lambda x, y: (int(ox - y / s), int(oy - x / s))
    for g in range(-100, 801, 100):                 # grid every 100 mm
        cv2.line(img, P(g, -800), P(g, 440), (230, 230, 230), 1)
        cv2.putText(img, f"x{g}", (P(g, 0)[0] + 3, P(g, 0)[1] - 3), 0, 0.35, (160, 160, 160), 1)
    for g in range(-800, 401, 100):
        cv2.line(img, P(-100, g), P(880, g), (230, 230, 230), 1)
        cv2.putText(img, f"y{g}", (P(-40, g)[0] + 2, P(-40, g)[1]), 0, 0.35, (160, 160, 160), 1)
    cv2.rectangle(img, P(300, 200), P(100, -250), (210, 230, 210), 1)
    cv2.putText(img, "touch-calibrated patch", (P(300, 200)[0] + 2, P(300, 200)[1] + 12), 0, 0.38, (120, 170, 120), 1)
    cv2.circle(img, P(0, 0), int(60 / s), (60, 60, 60), 2)
    cv2.putText(img, "arm base", (P(0, 0)[0] - 30, P(0, 0)[1] + 50), 0, 0.5, (60, 60, 60), 1)
    cv2.arrowedLine(img, P(0, 0), P(150, 0), (0, 0, 200), 2); cv2.putText(img, "x", P(160, -10), 0, 0.6, (0, 0, 200), 2)
    cv2.arrowedLine(img, P(0, 0), P(0, 150), (0, 150, 0), 2); cv2.putText(img, "y", P(-10, 170), 0, 0.6, (0, 150, 0), 2)
    # cam-4 field of view on the table: project image corners/bottom edge where valid
    fov = [px_to_table(u, v) for u, v in ((0, 719), (1279, 719), (1279, 560), (0, 560))]
    if all(fov):
        cv2.polylines(img, [np.array([P(*p) for p in fov], np.int32)], True, (200, 200, 120), 1)
        cv2.putText(img, "cam4 view (v>=560)", P(*fov[3]), 0, 0.4, (150, 150, 80), 1)
    for pose_name, pose in _poses().items():
        x, y = pose["xyz"][:2]
        cv2.drawMarker(img, P(x, y), (200, 0, 200), cv2.MARKER_TILTED_CROSS, 14, 2)
        cv2.putText(img, pose_name, (P(x, y)[0] + 8, P(x, y)[1] + 14), 0, 0.42, (200, 0, 200), 1)
    palette = [(200, 120, 0), (0, 120, 220), (40, 160, 40), (160, 40, 160), (40, 40, 200), (120, 120, 0)]
    labels = sorted({it["label"] for it in result["objects"]})
    for it in result["objects"]:
        if it.get("note"):
            continue
        col = palette[labels.index(it["label"]) % len(palette)]
        l, r = it["bottom_edge_mm"]; c = it["contact_mm"]
        far = it.get("far")
        if l and r and not far:
            cv2.line(img, P(*l), P(*r), col, 4)
        cv2.circle(img, P(*c), 6, col, 1 if far else -1)
        cv2.putText(img, f"{it['label']} {it['score']:.2f}" + (" (far, rough)" if far else ""), (P(*c)[0] + 7, P(*c)[1] - 6), 0, 0.45, col, 1)
    off = [it for it in result["objects"] if it.get("note")]
    cv2.putText(img, f"Scene map (rough, cam4 homography)  {result['timestamp']}", (10, 20), 0, 0.5, (0, 0, 0), 1)
    cv2.putText(img, "off-plane / not mapped: " + ", ".join(sorted({o["label"] for o in off})) if off else "",
                (10, 40), 0, 0.42, (90, 90, 90), 1)
    cv2.imwrite(path, img)


def _poses():
    try:
        return json.load(open(os.path.join(HERE, "poses.json")))
    except Exception:
        return {}


# ---------------------------------------------------------------- CLI
def _main(argv):
    if not argv:
        print(__doc__); return
    cmd = argv[0]
    if cmd == "map":
        img = argv[1] if len(argv) > 1 else os.path.join(HERE, "captures", "cams", "mat_cam4.jpg")
        r = scene_map(img)
        print(json.dumps({k: v for k, v in r.items() if k != "objects"}, indent=1))
        for it in r["objects"]:
            print(f"  {it['label']:18s} {it['score']:.2f} contact_mm={it['contact_mm']} {it.get('note', '')}")
    elif cmd == "snap":
        name, paths = argv[1], dict(a.split("=", 1) for a in argv[2:])
        s = snapshot(paths, name=name)
        print("\n".join(summary(s))); print("saved", s.get("saved"))
    elif cmd == "compare":
        ref, now = (json.load(open(p)) for p in argv[1:3])
        print(json.dumps(compare(ref, now), indent=1))
        print(json.dumps(object_moved_or_lifted(ref, now), indent=1))
    elif cmd == "health":
        print(available())
    else:
        print(__doc__)


if __name__ == "__main__":
    _main(sys.argv[1:])
