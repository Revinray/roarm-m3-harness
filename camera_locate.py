"""Camera localisation: where is each fixed USB camera in the arm's 3D frame?  (Windows Python: COM port + webcams)

    python camera_locate.py locate            # move the tip to ~14 safe spread points, find it in every fixed camera
                                              # (gripper open/close difference), DLT+RANSAC (+ PnP refinement) -> cameras_3d.json
    python camera_locate.py fit [run_dir]     # re-fit from a stored run (no motion)
    python camera_locate.py fov               # estimate the wrist camera focal length / image orientation (small tilt+base moves)
    python camera_locate.py point NAME|all    # point the tool (and the wrist camera) at a camera, GPU-detect it, refine
    python camera_locate.py show              # print cameras_3d.json

Frames: arm frame mm (x forward, y left, z up). Tool direction = (sin a3 cos b, sin a3 sin b, cos a3).
The tip pixel in each camera = centroid of |closed - open| gripper difference -> modelled as the 3D point JAW_BACK_MM
behind the reported (fixed-jaw) tip along the tool axis (the swept moving-jaw region is centred about mid-jaw).
"""
import json, math, os, random, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "cameras_3d.json")
CAPDIR = os.path.join(HERE, "captures", "camloc")
FIXED = ("side", "back", "front")
BOX_XY, BOX_CLEAR_R, BOX_CLEAR_Z = (240.0, -66.0), 95.0, 80.0    # teal box on the mat: tip >= table+80 within 95 mm of it
CAM_CLEAR_MM = 150.0              # never put the tip closer than this to an estimated camera centre
JAW_BACK_MM = 30.0
G_CLOSED, G_OPEN = 3.10, 2.30
WEBCAM_W_MM = 80.0               # typical USB webcam body width (for the detection size prior)
WRIST_FOV_DEG = 70.0              # fallback horizontal FOV of the wrist camera
IMG_W, IMG_H = 1280, 720

# (base angle rad, radius mm, z mm) - spread over the reachable volume; unreachable/unsafe ones are skipped
PLAN = [(0.0, 175, -45), (-0.5, 290, 60), (0.5, 260, -50), (1.0, 210, 30), (-1.0, 220, -40), (-1.0, 300, 190),
        (-0.3, 180, 250), (0.3, 310, 170), (1.0, 280, 240), (0.8, 160, 120), (-0.7, 160, 100), (0.0, 300, 120),
        (0.4, 220, 250), (-0.25, 310, 250), (0.6, 300, 0), (-0.65, 265, -25), (0.15, 230, 40), (-0.15, 250, 180)]
# supplementary low/mid points (the front camera sees little above z ~ 150)
PLAN2 = [(-0.9, 250, 20), (-0.45, 200, -30), (0.25, 290, -20), (0.7, 200, -40), (-0.2, 290, 90), (0.45, 170, 60),
         (-0.75, 300, 120), (0.95, 260, 100), (0.1, 260, -10), (-1.1, 180, 50)]
# default for locate(): PLAN2's low/mid points (front camera) + 4 high ones (side/back cameras); ~45 s per point
AUTO_PLAN = PLAN2 + [(-1.0, 300, 190), (-0.3, 180, 250), (0.3, 310, 170), (-0.25, 310, 250)]
A3_CANDS = (2.4, 2.0, 2.8, 1.6, 3.0, 1.2, 2.6, 1.8)


def R():
    import roarm
    return roarm


def kin():
    import kin as k
    return k


def _j(path, default=None):
    try:
        return json.load(open(path))
    except Exception:
        return default


def _w(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    json.dump(data, open(tmp, "w"), indent=1)
    os.replace(tmp, path)


def posix(p):
    p = str(p).replace("\\", "/")
    return "/home/" + p.split("/home/", 1)[1] if "/home/" in p else p


def cam_index(name):
    import skills
    return skills.CAMERA_NAMES[name]


def grab(idx):
    import bootstrap
    return bootstrap.grab(idx)


def tool_dir(b, a3):
    return (math.sin(a3) * math.cos(b), math.sin(a3) * math.sin(b), math.cos(a3))


# ------------------------------------------------------------------ safety helpers
def extra_ok(x, y, z, cams=None):
    """Task-specific keep-outs on top of roarm's checks: the teal box and the cameras themselves."""
    rr = R()
    if math.hypot(x - BOX_XY[0], y - BOX_XY[1]) < BOX_CLEAR_R and z < rr.table_z(x, y) + BOX_CLEAR_Z:
        return False
    for c in (cams or {}).values():
        if math.dist((x, y, z), c) < CAM_CLEAR_MM:
            return False
    return True


def pose_ok(x, y, z, a3, cams=None, joint_margin=0.0):
    """IK + roarm.check_pose (joint ranges, floor, sag) + extra keep-outs. joint_margin (rad): stay that far inside
    JOINT_RANGE so move_xyz's closed-loop re-aims cannot push a joint out of range. Returns q or None."""
    rr, k = R(), kin()
    if not extra_ok(x, y, z, cams):
        return None
    try:
        q = k.ik(x, y, z, a3)
        rr.check_pose(q)
        for j, v in zip("bset", q):
            lo, hi = rr.JOINT_RANGE[j]
            if not lo + joint_margin <= v <= hi - joint_margin:
                return None
        return q
    except Exception:
        return None


def known_cams():
    d = _j(OUT, {}) or {}
    return {n: v["C_mm"] for n, v in d.items() if isinstance(v, dict) and v.get("C_mm")}


def safe_move(x, y, z, a3, transit_z=80.0):
    """move_xyz with a transit above transit_z whenever the start or the goal is low (keeps joint-interpolated
    paths high over the box / mat)."""
    rr, k = R(), kin()
    st = rr.status()
    a3_now = k.tool_angle(st["s"], st["e"], st["t"])
    if st["z"] < transit_z - 5 and (math.dist((st["x"], st["y"]), (x, y)) > 20 or z > st["z"]):
        rr.move_xyz(st["x"], st["y"], transit_z, a3=a3_now, verbose=False)
    if z < transit_z - 5:
        if pose_ok(x, y, transit_z, a3) is not None:
            rr.move_xyz(x, y, transit_z, a3=a3, verbose=False)
    return rr.move_xyz(x, y, z, a3=a3, verbose=False)


def set_grip(g):
    R().send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=1.0)
    time.sleep(0.4)


def go_home():
    import skills
    return skills.home()


# ------------------------------------------------------------------ geometry: DLT, RANSAC, PnP
def dlt(X, U):
    """Normalised DLT: X (n,3) mm, U (n,2) px -> P (3,4)."""
    import numpy as np
    X, U = np.asarray(X, float), np.asarray(U, float)
    mx, sx = X.mean(0), np.sqrt(((X - X.mean(0)) ** 2).sum(1).mean() / 3)
    mu, su = U.mean(0), np.sqrt(((U - U.mean(0)) ** 2).sum(1).mean() / 2)
    T3 = np.diag([1 / sx] * 3 + [1.0]); T3[:3, 3] = -mx / sx
    T2 = np.diag([1 / su] * 2 + [1.0]); T2[:2, 2] = -mu / su
    Xn = (T3 @ np.c_[X, np.ones(len(X))].T).T; Un = (T2 @ np.c_[U, np.ones(len(U))].T).T
    A = []
    for (x, y, z, _), (u, v, _) in zip(Xn, Un):
        A.append([x, y, z, 1, 0, 0, 0, 0, -u * x, -u * y, -u * z, -u])
        A.append([0, 0, 0, 0, x, y, z, 1, -v * x, -v * y, -v * z, -v])
    Pn = np.linalg.svd(np.array(A))[2][-1].reshape(3, 4)
    return np.linalg.inv(T2) @ Pn @ T3


def project(P, X):
    import numpy as np
    X = np.asarray(X, float)
    h = (P @ np.c_[X, np.ones(len(X))].T).T
    return h[:, :2] / h[:, 2:3]


def ransac_dlt(X, U, thr=18.0, iters=600, seed=1):
    import numpy as np
    X, U = np.asarray(X, float), np.asarray(U, float)
    n = len(X)
    rng = random.Random(seed)
    best = None
    for _ in range(iters if n > 7 else 1):
        idx = rng.sample(range(n), 7) if n > 7 else list(range(n))
        try:
            P = dlt(X[idx], U[idx])
        except Exception:
            continue
        e = np.linalg.norm(project(P, X) - U, axis=1)
        inl = e < thr
        if best is None or inl.sum() > best.sum() or (inl.sum() == best.sum() and e[inl].mean() < best_e):
            best, best_e = inl, e[inl].mean() if inl.any() else 1e9
    for _ in range(3):                                   # refit on inliers, re-score
        if best.sum() < 6:
            break
        P = dlt(X[best], U[best])
        e = np.linalg.norm(project(P, X) - U, axis=1)
        new = e < thr
        if (new == best).all():
            break
        best = new
    return P, best, e


def decompose(P):
    """-> K (3,3), Rw2c (3,3), C (3,), optical axis (3,) in the arm frame."""
    import numpy as np, cv2
    P = P / np.linalg.norm(P[2, :3])
    M = P[:, :3]
    C = -np.linalg.inv(M) @ P[:, 3]
    if np.linalg.det(M) < 0:
        P = -P; M = -M
    K, Rm = cv2.decomposeProjectionMatrix(P)[:2]
    K = K / K[2, 2]
    axis = M[2] / np.linalg.norm(M[2])
    return K, Rm, C, axis


def pnp_refine(X, U, f0):
    """Pinhole with principal point at the image centre, square pixels, no distortion; scan f, solvePnP each.
    Fewer DoF than the DLT -> camera centre much better conditioned. Returns dict or None."""
    import numpy as np, cv2
    X, U = np.asarray(X, np.float64), np.asarray(U, np.float64)
    best = None
    fs = sorted(set([float(f) for f in np.geomspace(350, 2600, 60)] + ([float(f0)] if f0 and 200 < f0 < 4000 else [])))
    for f in fs:
        K = np.array([[f, 0, IMG_W / 2], [0, f, IMG_H / 2], [0, 0, 1.0]])
        ok, rv, tv = cv2.solvePnP(X, U, K, None, flags=cv2.SOLVEPNP_EPNP)
        if not ok:
            continue
        ok, rv, tv = cv2.solvePnP(X, U, K, None, rv, tv, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        pr = cv2.projectPoints(X, rv, tv, K, None)[0].reshape(-1, 2)
        Rm = cv2.Rodrigues(rv)[0]
        if ((Rm @ X.T).T + tv.ravel())[:, 2].min() <= 0:
            continue                                     # points behind the camera
        rms = float(np.sqrt(np.mean(np.sum((pr - U) ** 2, 1))))
        if best is None or rms < best["rms"]:
            best = {"f": f, "rms": rms, "R": Rm, "t": tv.ravel()}
    if best is None:
        return None
    Rm, t = best["R"], best["t"]
    best["C"] = -Rm.T @ t
    best["axis"] = Rm[2]
    return best


# ------------------------------------------------------------------ tip finding (open/close difference)
def diff_components(closed_path, open_path, thr=28, min_area=150, ignore=None):
    import cv2, numpy as np
    A, B = cv2.imread(closed_path), cv2.imread(open_path)
    if A is None or B is None:
        return [], None
    ga = cv2.GaussianBlur(cv2.cvtColor(A, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    gb = cv2.GaussianBlur(cv2.cvtColor(B, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    m = (cv2.absdiff(ga, gb) > thr).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    if ignore is not None:
        m[ignore] = 0
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    comps = []
    for i in range(1, n):
        a = int(st[i, cv2.CC_STAT_AREA])
        if a < min_area:
            continue
        x, y, w, h = (int(v) for v in st[i][:4])
        if w > 0.6 * m.shape[1] or h > 0.8 * m.shape[0]:
            continue                                     # global exposure change, not the jaw
        if x <= 2 or y <= 2 or x + w >= m.shape[1] - 2 or y + h >= m.shape[0] - 2:
            continue                                     # touches the border: person/cloth/cable or a cut-off jaw
        if h > 4 * w or w > 4 * h:
            continue                                     # long thin streak (curtain fold, cable edge)
        comps.append({"uv": [float(cen[i][0]), float(cen[i][1])], "area": a, "bbox": [x, y, w, h]})
    comps.sort(key=lambda c: -c["area"])
    return comps, m


def model_point(row):
    """3D point the diff centroid corresponds to: JAW_BACK_MM behind the fixed-jaw tip along the tool."""
    d = tool_dir(row["b"], row["a3"])
    return [row["xyz"][i] - JAW_BACK_MM * d[i] for i in range(3)]


# ------------------------------------------------------------------ step 1: collect + fit
def plan_points(n_max=16, plan=None):
    out = []
    for b, r, z in (plan or PLAN):
        x, y = r * math.cos(b), r * math.sin(b)
        for a3 in A3_CANDS:
            if pose_ok(x, y, z, a3) is not None:
                out.append((round(x, 1), round(y, 1), float(z), a3)); break
    return out[:n_max]


def collect(n_max=16, cams=FIXED, plan=None):
    import cv2
    rr, k = R(), kin()
    run = os.path.join(CAPDIR, time.strftime("run_%Y%m%d_%H%M%S"))
    os.makedirs(run, exist_ok=True)
    pts = plan_points(n_max, plan)
    print(f"[collect] {len(pts)} planned points -> {run}")
    idx = {c: cam_index(c) for c in cams}
    rows = []
    set_grip(G_CLOSED)
    for i, (x, y, z, a3) in enumerate(pts):
        try:
            st = safe_move(x, y, z, a3)
        except Exception as e:
            print(f"  p{i} ({x},{y},{z}) a3 {a3}: SKIP {type(e).__name__}: {e}"); continue
        set_grip(G_CLOSED); time.sleep(0.3)
        st = rr.status()
        row = {"i": i, "cmd": [x, y, z, a3], "xyz": [st["x"], st["y"], st["z"]], "b": st["b"],
               "a3": k.tool_angle(st["s"], st["e"], st["t"]), "frames": {}}
        closed = {c: grab(j) for c, j in idx.items()}
        set_grip(G_OPEN); time.sleep(0.4)
        opened = {c: grab(j) for c, j in idx.items()}
        set_grip(G_CLOSED)
        for c in cams:
            if closed[c] is None or opened[c] is None:
                continue
            pc, po = os.path.join(run, f"p{i:02d}_{c}_closed.jpg"), os.path.join(run, f"p{i:02d}_{c}_open.jpg")
            cv2.imwrite(pc, closed[c]); cv2.imwrite(po, opened[c])
            row["frames"][c] = [os.path.basename(pc), os.path.basename(po)]
        rows.append(row)
        print(f"  p{i} at ({st['x']:.0f},{st['y']:.0f},{st['z']:.0f}) a3 {row['a3']:.2f}  cams {list(row['frames'])}")
        _w(os.path.join(run, "points.json"), {"rows": rows, "jaw_back_mm": JAW_BACK_MM})
    return run


def pnp_ransac(X, U, thr=20.0, fs=None):
    """Robust pinhole fit (principal point = image centre, square pixels, no distortion) with an f scan:
    solvePnPRansac per f, keep the f with most inliers (then lowest rms). Returns dict or None."""
    import numpy as np, cv2
    X, U = np.asarray(X, np.float64), np.asarray(U, np.float64)
    if len(X) < 6:
        return None
    best = None
    for f in (fs if fs is not None else np.geomspace(380, 2600, 45)):
        K = np.array([[f, 0, IMG_W / 2], [0, f, IMG_H / 2], [0, 0, 1.0]])
        try:
            ok, rv, tv, inl = cv2.solvePnPRansac(X, U, K, None, iterationsCount=300, reprojectionError=thr,
                                                 confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
        except cv2.error:
            continue
        if not ok or inl is None or len(inl) < 6:
            continue
        idx = inl.ravel()
        ok, rv, tv = cv2.solvePnP(X[idx], U[idx], K, None, rv, tv, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        Rm = cv2.Rodrigues(rv)[0]
        if ((Rm @ X[idx].T).T + tv.ravel())[:, 2].min() <= 0:
            continue
        pr = cv2.projectPoints(X, rv, tv, K, None)[0].reshape(-1, 2)
        e = np.linalg.norm(pr - U, axis=1)
        m = e < thr
        if m.sum() < 6:
            continue
        rms = float(np.sqrt(np.mean(e[m] ** 2)))
        key = (int(m.sum()), -rms)
        if best is None or key > best["key"]:
            best = {"key": key, "f": float(f), "rms": rms, "R": Rm, "t": tv.ravel(), "inl": m, "e": e, "K": K}
    if best is None:
        return None
    Rm, t = best["R"], best["t"]
    best["C"] = -Rm.T @ t
    best["axis"] = Rm[2]
    best["P"] = best["K"] @ np.c_[Rm, t[:, None]]
    return best


def flicker_mask(run, rows, cam, frac=0.3):
    """Pixels that change between open/close in >= frac of the points (blinking LEDs, a printer display, a
    curtain in a draught) -> ignored. The jaw moves around, so it never accumulates."""
    import numpy as np
    acc, n = None, 0
    for row in rows:
        fr = row["frames"].get(cam)
        if not fr:
            continue
        rd = row.get("_run", run)
        _, m = diff_components(os.path.join(rd, fr[0]), os.path.join(rd, fr[1]))
        if m is None:
            continue
        acc = (m > 0).astype(np.float32) if acc is None else acc + (m > 0)
        n += 1
    return None if acc is None or n < 5 else (acc / n) >= frac


def fit_camera(run, rows, cam, verbose=True):
    """Tip candidates = open/close difference blobs (flicker-masked). Initial pick = largest blob; robust PnP
    (f-scan RANSAC); then each point re-picks the candidate nearest the model prediction (restricted to 80 px)
    and the model is refit (3 rounds). DLT on the final inliers is reported too. Returns (result, table)."""
    import numpy as np
    fm = flicker_mask(run, rows, cam)
    pts = []
    for row in rows:
        fr = row["frames"].get(cam)
        if not fr:
            continue
        rd = row.get("_run", run)
        comps, _ = diff_components(os.path.join(rd, fr[0]), os.path.join(rd, fr[1]), ignore=fm)
        pts.append({"i": row["i"], "X": model_point(row), "comps": comps[:6]})
    res = {"camera": cam}
    pick = {p["i"]: (p["comps"][0]["uv"] if p["comps"] else None) for p in pts}
    model, thr = None, 30.0
    for rnd in range(4):
        ids = [p["i"] for p in pts if pick[p["i"]] is not None]
        if len(ids) < 8:
            break
        X = [next(p["X"] for p in pts if p["i"] == i) for i in ids]
        U = [pick[i] for i in ids]
        m = pnp_ransac(X, U, thr=thr)
        if m is None:
            break
        model = (m, ids)
        pr = project(m["P"], [p["X"] for p in pts])
        for p, q in zip(pts, pr):              # re-pick near the prediction
            near = [c for c in p["comps"] if math.dist(c["uv"], q) < 80]
            pick[p["i"]] = min(near, key=lambda c: math.dist(c["uv"], q))["uv"] if near else None
        thr = 20.0
    table = []
    for p in pts:
        table.append({"i": p["i"], "X": p["X"], "uv": pick[p["i"]], "n_comps": len(p["comps"]),
                      "cands": [c["uv"] for c in p["comps"]]})
    ids = [p["i"] for p in pts if pick[p["i"]] is not None]
    res["n_candidates"] = len(ids)
    if len(ids) < 8:
        res["error"] = f"only {len(ids)} consistent tip detections (need >= 8)"
        return res, table
    X = np.array([next(p["X"] for p in pts if p["i"] == i) for i in ids]); U = np.array([pick[i] for i in ids])
    m = pnp_ransac(X, U, thr=15.0)
    if m is None or m["inl"].sum() < 8:
        res["error"] = f"only {0 if m is None else int(m['inl'].sum())} RANSAC inliers (need >= 8)"
        return res, table
    # fine f scan around the best
    m2 = pnp_ransac(X, U, thr=15.0, fs=np.linspace(m["f"] * 0.85, m["f"] * 1.15, 31))
    m = m2 if m2 and m2["key"] >= m["key"] else m
    inl = m["inl"]
    res["n_points"] = int(inl.sum())
    res["pnp"] = {"C_mm": [round(float(v), 1) for v in m["C"]], "axis": [round(float(v), 3) for v in m["axis"]],
                  "rms_px": round(m["rms"], 2), "f_px": round(m["f"], 1), "P": m["P"].tolist()}
    Pd = dlt(X[inl], U[inl])
    e_in = np.linalg.norm(project(Pd, X[inl]) - U[inl], axis=1)
    K, Rm, C, axis = decompose(Pd)
    res["dlt"] = {"C_mm": [round(float(v), 1) for v in C], "axis": [round(float(v), 3) for v in axis],
                  "rms_px": round(float(np.sqrt(np.mean(e_in ** 2))), 2), "fx": round(float(K[0, 0]), 1),
                  "fy": round(float(K[1, 1]), 1), "pp": [round(float(K[0, 2]), 1), round(float(K[1, 2]), 1)],
                  "P": Pd.tolist()}
    res["model"] = "pnp"                     # DLT has 11 DoF: unstable with ~10 points (reported for comparison)
    res["C_mm"], res["axis"], res["rms_px"] = res["pnp"]["C_mm"], res["pnp"]["axis"], res["pnp"]["rms_px"]
    res["inlier_points"] = [i for i, ok in zip(ids, inl) if ok]
    res["outlier_points"] = [i for i, ok in zip(ids, inl) if not ok] + [p["i"] for p in pts if pick[p["i"]] is None]
    # leave-one-out spread of C (how well determined it is)
    loo = []
    ii = np.where(inl)[0]
    for k in ii:
        sel = [j for j in ii if j != k]
        mm = pnp_ransac(X[sel], U[sel], thr=15.0, fs=np.linspace(m["f"] * 0.8, m["f"] * 1.2, 17))
        if mm is not None:
            loo.append(mm["C"])
    if loo:
        res["C_loo_spread_mm"] = round(float(np.max(np.linalg.norm(np.array(loo) - m["C"], axis=1))), 1)
    if verbose:
        print(f"[fit] {cam}: {res['n_points']}/{len(ids)} inliers  PnP C={res['pnp']['C_mm']} rms {res['pnp']['rms_px']} "
              f"f {res['pnp']['f_px']} LOO spread {res.get('C_loo_spread_mm')} | DLT C={res['dlt']['C_mm']} rms {res['dlt']['rms_px']}")
    return res, table


def overlay(run, rows, cam, res, table):
    """Contact sheet of the last closed frame with all detections + reprojections."""
    import cv2, numpy as np
    last = [r for r in rows if cam in r["frames"]]
    if not last:
        return None
    mid = last[len(last) // 2]
    img = cv2.imread(os.path.join(mid.get("_run", run), mid["frames"][cam][0]))
    P = np.array(res["pnp"]["P"]) if res.get("pnp") else None
    for t in table:
        if t["uv"]:
            u, v = (int(round(c)) for c in t["uv"])
            ok = t["i"] in res.get("inlier_points", [])
            for cu, cv_ in t.get("cands", []):
                cv2.circle(img, (int(cu), int(cv_)), 4, (255, 255, 0), -1)
            cv2.circle(img, (u, v), 9, (0, 255, 0) if ok else (0, 0, 255), 2)
            cv2.putText(img, str(t["i"]), (u + 8, v - 8), 0, 0.6, (0, 255, 255), 2)
        if P is not None:
            pu, pv = project(P, [t["X"]])[0]
            cv2.drawMarker(img, (int(pu), int(pv)), (255, 0, 255), cv2.MARKER_CROSS, 14, 2)
    out = os.path.join(run, f"fit_{cam}.jpg")
    cv2.imwrite(out, img)
    return out


def load_rows(runs):
    """runs: one run dir or a comma-separated list (merged; point ids renumbered)."""
    rows = []
    for rd in str(runs).split(","):
        for r in _j(os.path.join(rd, "points.json"))["rows"]:
            rows.append({**r, "_run": rd, "i": len(rows), "orig": [os.path.basename(rd), r["i"]]})
    return rows


def fit(runs, cams=FIXED, save=True):
    rows = load_rows(runs)
    run = str(runs).split(",")[-1]
    db = _j(OUT, {}) or {}
    summary = {}
    for cam in cams:
        res, table = fit_camera(run, rows, cam)
        _w(os.path.join(run, f"fit_{cam}.json"), {"result": res, "table": table})
        if res.get("pnp"):
            overlay(run, rows, cam, res, table)
        summary[cam] = res
        if save and res.get("C_mm"):
            db[cam] = {"C_mm": res["C_mm"], "axis": res["axis"], "rms_px": res["rms_px"], "n_points": res["n_points"],
                       "model": res["model"], "dlt_C_mm": res["dlt"]["C_mm"], "dlt_rms_px": res["dlt"]["rms_px"],
                       "source": "auto", "time": time.strftime("%Y-%m-%d %H:%M:%S"), "run": ",".join(os.path.relpath(r, HERE).replace(os.sep, "/") for r in str(runs).split(",")),
                       "f_px": res.get("pnp", {}).get("f_px"), "C_loo_spread_mm": res.get("C_loo_spread_mm")}
    if save:
        _w(OUT, db)
    return summary


def locate(n_max=14, plan=None):
    """Full auto estimate: collect (moves the arm, ~45 s/point) -> fit -> save -> home."""
    try:
        run = collect(n_max, plan=plan or AUTO_PLAN)
    finally:
        try:
            set_grip(G_CLOSED); go_home()
        except Exception as e:
            print("home failed:", e)
    return run, fit(run)


# ------------------------------------------------------------------ wrist camera intrinsics (rough)
def wrist_fov(save=True):
    """Tilt the wrist by +0.08 rad (and the base by +0.08) in a level look-out pose; phase-correlate the wrist
    image -> focal length (px) and which image direction is +tilt / +base."""
    import cv2, numpy as np
    rr, k = R(), kin()
    idx = cam_index("wrist")
    x, y, z, a3 = 230.0, 0.0, 200.0, 1.45
    safe_move(x, y, z, a3)
    def g():
        f = grab(idx); return np.float32(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
    st = rr.status(); q = [st[c] for c in "bset"]
    win = cv2.createHanningWindow((IMG_W, IMG_H), cv2.CV_32F)
    f0 = g()
    rr.move_joints([q[0], q[1], q[2], q[3] + 0.08], verbose=False, approach=False); time.sleep(0.6)
    st1 = rr.status(); f1 = g()
    (dx_t, dy_t), resp_t = cv2.phaseCorrelate(f0, f1, win)
    rr.move_joints([q[0] + 0.08, q[1], q[2], q[3]], verbose=False, approach=False); time.sleep(0.6)
    st2 = rr.status(); f2 = g()
    (dx_b, dy_b), resp_b = cv2.phaseCorrelate(f0, f2, win)
    dt, db = st1["t"] - st["t"], st2["b"] - st["b"]
    f_t = math.hypot(dx_t, dy_t) / math.tan(abs(dt)) if abs(dt) > 0.01 else None
    out = {"tilt_shift_px": [round(dx_t, 1), round(dy_t, 1)], "tilt_rad": round(dt, 4), "resp_tilt": round(resp_t, 3),
           "base_shift_px": [round(dx_b, 1), round(dy_b, 1)], "base_rad": round(db, 4), "resp_base": round(resp_b, 3),
           "f_px_from_tilt": f_t and round(f_t, 1),
           "f_px_from_base_upper": round(math.hypot(dx_b, dy_b) / math.tan(abs(db)), 1) if abs(db) > 0.01 else None}
    if f_t:
        out["hfov_deg"] = round(math.degrees(2 * math.atan(IMG_W / 2 / f_t)), 1)
    # image direction of a target that sits toward +b (scene moves opposite to the camera's rotation)
    out["img_dir_plus_b"] = [round(-dx_b / max(1e-6, math.hypot(dx_b, dy_b)), 2), round(-dy_b / max(1e-6, math.hypot(dx_b, dy_b)), 2)]
    # +t tips the tool DOWN -> scene moves up in the image if image-up = tool 'up'; target 'below' the tool direction:
    out["img_dir_tool_down"] = [round(-dx_t / max(1e-6, math.hypot(dx_t, dy_t)), 2), round(-dy_t / max(1e-6, math.hypot(dx_t, dy_t)), 2)]
    rr.move_joints(q, verbose=False)
    if save:
        db_ = _j(OUT, {}) or {}
        db_["_wrist"] = {**out, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        _w(OUT, db_)
    print("[fov]", json.dumps(out))
    return out


def wrist_model():
    w = (_j(OUT, {}) or {}).get("_wrist") or {}
    f = w.get("f_px_from_tilt")
    if not f or not 300 < f < 3000 or w.get("resp_tilt", 0) < 0.05:
        f = IMG_W / 2 / math.tan(math.radians(WRIST_FOV_DEG / 2))
    pb = w.get("img_dir_plus_b") or [1.0, 0.0]
    td = w.get("img_dir_tool_down") or [0.0, 1.0]
    return f, pb, td


# ------------------------------------------------------------------ step 2: point at a camera
def aim_pose(A, cams=None, rho_pref=250.0):
    """Search safe tip positions + tool angles so the tool axis points as closely as possible at A (mm).
    Returns dict(x,y,z,a3,b,err_deg,...) or None."""
    import numpy as np
    k = kin()
    bA = math.atan2(A[1], A[0])
    lo, hi = R().JOINT_RANGE["b"]
    bc = max(lo + 0.05, min(hi - 0.05, bA))
    best = None
    for db in (0.0, -0.1, 0.1, -0.2, 0.2, -0.35, 0.35):
        b = bc + db
        if not lo < b < hi:
            continue
        for r in range(150, 316, 15):
            for z in range(-30, 301, 15):
                x, y = r * math.cos(b), r * math.sin(b)
                d = np.array(A, float) - (x, y, z)
                n = np.linalg.norm(d)
                if n < CAM_CLEAR_MM:
                    continue
                d /= n
                h = d[0] * math.cos(b) + d[1] * math.sin(b)
                a3 = math.atan2(h, d[2])
                dot = math.sin(a3) * h + math.cos(a3) * d[2]
                err = math.degrees(math.acos(max(-1.0, min(1.0, dot))))
                if best is not None and err > best["err_deg"] + 3:
                    continue
                rho = math.hypot(math.hypot(x, y) - k.R0, z - k.Z0)
                score = err + 0.02 * abs(rho - rho_pref)
                if best is not None and score >= best["score"]:
                    continue
                if pose_ok(x, y, z, a3, cams, joint_margin=0.15) is None:
                    continue
                best = {"x": round(x, 1), "y": round(y, 1), "z": float(z), "a3": round(a3, 3), "b": round(b, 3),
                        "err_deg": round(err, 1), "score": score, "dist_mm": round(float(n), 0)}
    return best


def detect_cams(path):
    import scene
    try:
        ds = scene.detect(posix(path), ["webcam", "camera"], score_thr=0.2)
    except Exception as e:
        return None, f"detector unavailable: {e}"
    return [d for d in ds if d["label"] in ("webcam", "camera")], None


def _annotate(path, out, det, note):
    import cv2
    img = cv2.imread(path)
    H, W = img.shape[:2]
    cv2.line(img, (W // 2 - 40, H // 2), (W // 2 + 40, H // 2), (0, 0, 255), 2)
    cv2.line(img, (W // 2, H // 2 - 40), (W // 2, H // 2 + 40), (0, 0, 255), 2)
    if det:
        x0, y0, x1, y1 = (int(v) for v in det["bbox_xyxy"])
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 3)
        cv2.line(img, (W // 2, H // 2), ((x0 + x1) // 2, (y0 + y1) // 2), (0, 255, 255), 2)
        cv2.putText(img, f"{det['label']} {det['score']:.2f}", (x0, max(20, y0 - 8)), 0, 0.8, (0, 255, 0), 2)
    cv2.putText(img, note, (10, 30), 0, 0.8, (0, 0, 255), 2)
    cv2.imwrite(out, img)
    return out


def point_at(name, max_iter=3, tol_deg=4.0, go_home_after=False):
    """Point the tool + wrist camera at camera `name` (needs cameras_3d.json), detect it, refine the bearing."""
    import cv2, numpy as np
    db = _j(OUT, {}) or {}
    if name not in db or not db[name].get("C_mm"):
        return {"ok": False, "error": f"no 3D estimate for camera '{name}' (run locate_cameras first)", "known": [k for k in db if not k.startswith("_")]}
    C = np.array(db[name]["C_mm"], float)
    A = C.copy()
    others = {n: v for n, v in known_cams().items() if n != name}
    f, pb, td = wrist_model()
    os.makedirs(CAPDIR, exist_ok=True)
    hist, final = [], None
    for it in range(max_iter + 1):
        pose = aim_pose(A.tolist(), cams={**others, name: C.tolist()})
        if pose is None:
            return {"ok": False, "error": "no safe pose can point toward this camera", "C_mm": C.tolist(), "history": hist}
        st = safe_move(pose["x"], pose["y"], pose["z"], pose["a3"])
        time.sleep(0.4)
        frame = grab(cam_index("wrist"))
        for _retry in range(3):          # black/None frame (USB bandwidth while other cams record) -> the detector "found" the
            if frame is not None and float(frame.mean()) >= 3.0: break        # whole frame and reported 0 deg (2026-11-29)
            time.sleep(1.0); frame = grab(cam_index("wrist"))
        black = frame is None or float(frame.mean()) < 3.0
        if frame is None: frame = np.zeros((IMG_H, IMG_W, 3), np.uint8)
        raw = os.path.join(CAPDIR, f"point_{name}_it{it}_raw.jpg"); cv2.imwrite(raw, frame)
        dets, err = (None, "wrist frame black") if black else detect_cams(raw)
        det, off = None, None
        if dets:
            # weak detector scores (0.2-0.4) -> rank by score + expected apparent size (webcam ~WEBCAM_W_MM wide at the
            # predicted distance) + closeness to the image centre (where the 3D estimate says it should be)
            D_pred = math.dist((pose["x"], pose["y"], pose["z"]), A)
            w_exp = f * WEBCAM_W_MM / max(D_pred, 50.0)
            def cost(d):
                x0, y0, x1, y1 = d["bbox_xyxy"]
                r = math.hypot((x0 + x1) / 2 - IMG_W / 2, (y0 + y1) / 2 - IMG_H / 2) / (0.25 * IMG_W)
                return abs(math.log(max(x1 - x0, 5) / w_exp)) + 0.5 * r - 2.0 * d["score"]
            det = min(dets, key=cost)
            cu, cv_ = (det["bbox_xyxy"][0] + det["bbox_xyxy"][2]) / 2, (det["bbox_xyxy"][1] + det["bbox_xyxy"][3]) / 2
            du, dv = cu - IMG_W / 2, cv_ - IMG_H / 2
            # angular offsets: along +b (sideways) and 'down' relative to the tool, using the measured image orientation
            # pixel offset = side_px * pb + down_px * td  (measured image directions; not orthogonal: camera roll + parallax)
            det_ = pb[0] * td[1] - pb[1] * td[0]
            if abs(det_) > 0.3:
                side_px = (du * td[1] - dv * td[0]) / det_
                down_px = (pb[0] * dv - pb[1] * du) / det_
            else:
                side_px, down_px = du * pb[0] + dv * pb[1], du * td[0] + dv * td[1]
            off = {"du_px": round(du, 1), "dv_px": round(dv, 1), "err_side_deg": round(math.degrees(math.atan(side_px / f)), 1),
                   "err_down_deg": round(math.degrees(math.atan(down_px / f)), 1),
                   "err_deg": round(math.degrees(math.atan(math.hypot(du, dv) / f)), 1)}
        note = f"{name} it{it} aim_err {pose['err_deg']}deg" + (f" det_err {off['err_deg']}deg" if off else " no detection")
        img = _annotate(raw, os.path.join(CAPDIR, f"point_{name}_it{it}.jpg"), det, note)
        rec = {"iter": it, "aim": [round(float(v), 1) for v in A], "pose": pose, "tip": [round(st[c], 1) for c in "xyz"],
               "detection": det and {"label": det["label"], "score": round(det["score"], 3), "bbox": [round(v) for v in det["bbox_xyxy"]]},
               "offset": off, "image": img, "detector_error": err}
        hist.append(rec); final = rec
        if off is None or off["err_deg"] <= tol_deg or it == max_iter:
            break
        if off["err_deg"] > 15.0:
            rec["note"] = "detection > 15 deg off-axis: probably not the target camera; no refinement"
            break
        # refine: rotate the aim point about the base axis by the sideways error, raise/lower by the vertical error
        D = float(np.linalg.norm(A - (st["x"], st["y"], st["z"])))
        rh = math.hypot(A[0], A[1])
        dbeta = math.radians(off["err_side_deg"]) * D / max(rh, 1.0)
        bA = math.atan2(A[1], A[0]) + dbeta
        A = np.array([rh * math.cos(bA), rh * math.sin(bA), A[2] - math.tan(math.radians(off["err_down_deg"])) * D])
    out = {"camera": name, "C_mm": C.tolist(), "aim_final_mm": final["aim"], "pose_aim_err_deg": final["pose"]["err_deg"],
           "detected": final["offset"] is not None, "offset": final["offset"], "iterations": len(hist),
           "path": final["image"], "posix_path": posix(final["image"]), "history": hist, "wrist_f_px": round(f, 1)}
    if final["offset"] is not None:
        out["angular_error_deg"] = final["offset"]["err_deg"]
    # remember the pointing-refined aim (does not overwrite the auto estimate)
    db = _j(OUT, {}) or {}
    if name in db:
        db[name]["pointing"] = {"aim_mm": final["aim"], "angular_error_deg": out.get("angular_error_deg"),
                                "pose_aim_err_deg": final["pose"]["err_deg"], "detected": out["detected"],
                                "image": os.path.relpath(final["image"], HERE).replace(os.sep, "/"), "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        _w(OUT, db)
    if go_home_after:
        go_home()
    return out


def adjust(name, dx=0.0, dy=0.0, dz=0.0):
    db = _j(OUT, {}) or {}
    if name not in db or name.startswith("_"):
        return {"ok": False, "error": f"no stored pose for '{name}'", "known": [k for k in db if not k.startswith("_")]}
    e = db[name]
    e.setdefault("C_mm_auto", list(e["C_mm"]))
    e["C_mm"] = [round(e["C_mm"][0] + float(dx), 1), round(e["C_mm"][1] + float(dy), 1), round(e["C_mm"][2] + float(dz), 1)]
    e["source"] = "llm_adjusted"
    e.setdefault("adjustments", []).append({"d_mm": [float(dx), float(dy), float(dz)], "time": time.strftime("%Y-%m-%d %H:%M:%S")})
    _w(OUT, db)
    return {"ok": True, "camera": name, **e}


if __name__ == "__main__":
    a = sys.argv[1:] or ["show"]
    if a[0] == "locate":
        run, summ = locate(int(a[1]) if len(a) > 1 else 14)
        print(json.dumps({k: {kk: v.get(kk) for kk in ("C_mm", "rms_px", "n_points", "model", "error")} for k, v in summ.items()}, indent=1))
    elif a[0] == "collect":
        try:
            print(collect(int(a[1]) if len(a) > 1 else 16, plan=PLAN2 if "--plan2" in a else None), flush=True)
        finally:
            set_grip(G_CLOSED); go_home()
    elif a[0] == "fit":
        run = a[1] if len(a) > 1 else sorted(d for d in (os.path.join(CAPDIR, x) for x in os.listdir(CAPDIR)) if os.path.basename(d).startswith("run_"))[-1]
        summ = fit(run, save="--nosave" not in a)
        print(json.dumps({k: {kk: v.get(kk) for kk in ("C_mm", "rms_px", "n_points", "model", "error", "dlt", "pnp")} for k, v in summ.items()}, indent=1, default=str))
    elif a[0] == "plan":
        for p in plan_points():
            print(p)
    elif a[0] == "fov":
        try:
            wrist_fov()
        finally:
            go_home()
    elif a[0] == "point":
        names = [n for n in FIXED] if a[1] == "all" else [a[1]]
        try:
            for n in names:
                r = point_at(n)
                print(json.dumps({k: v for k, v in r.items() if k != "history"}, indent=1))
        finally:
            go_home()
    else:
        print(json.dumps(_j(OUT, {}), indent=1))
