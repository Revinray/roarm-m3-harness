"""Camera calibration with a HELD ArUco cube as the target (robust to a busy background; no tip-pixel guessing).

The cube is gripped with roll GRASP_ROLL (radial jaw gap, fixed jaw = tool tip on the base side), so its centre is at
tip + (CUBE/2 + FIXED_CLEAR) along the outward radial direction (cubepick geometry). At each grid point the arm lowers
the cube until it touches the table (guarded descent), so the cube sits exactly like a resting cube, then every fixed
camera reads its tags. Per camera: homography  tag-centre pixel -> cube-centre table xy  (RANSAC), saved to
logs/cube_homography.json and used by cubes.find_cubes.

usage: cube_wand.py hold            open the jaws at a reachable pose so a person can insert cube (any letter)
       cube_wand.py grip            close on it
       cube_wand.py run [letter]    move the held cube over the grid, record, fit
"""
import sys, json, math, os, time
import numpy as np, cv2
import roarm as R, cubes, cubepick as CP, skills as S

HERE = os.path.dirname(os.path.abspath(__file__))
A3 = 3.0
OFFSET = cubes.CUBE_MM / math.sqrt(2) + 3.0   # tip -> cube centre (+radial): cube held DIAGONALLY (corner on the fixed jaw; the arcing jaw wedges a square grip out)


def grid():
    pts = []
    for r in (175.0, 215.0, 255.0):
        for b in np.linspace(-0.9, 0.9, 5):
            pts.append((r * math.cos(b), r * math.sin(b)))
    return pts


def table_cams():
    c = json.load(open(os.path.join(HERE, "cameras.json")))
    return {k: v for k, v in c.items() if not k.startswith("_") and k != "wrist" and isinstance(v, int)}


def shoot_all():
    out = {}
    for name, idx in table_cams().items():
        f = cubes.grab(idx, 8)
        if f is not None:
            out[name] = f
    return out


def tags_of(letter, img):
    cs, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    res = []
    if ids is not None:
        for cc, i in zip(cs, ids.ravel()):
            if int(i) // 6 == cubes.NAMES.index(letter):
                p = cc.reshape(4, 2)
                res.append({"id": int(i), "u": p.mean(0).tolist(), "area": float(cv2.contourArea(p.astype(np.float32)))})
    return res


def run(letter):
    st = R.status(); R.seed_last_cmd(st)
    rec = []; g0 = R.status()["g"]; blind = 0
    for k, (cx, cy) in enumerate(grid()):
        u = np.array([cx, cy]) / math.hypot(cx, cy)
        tx, ty = np.array([cx, cy]) - OFFSET * u
        tz = R.table_z(tx, ty)
        try:
            R.move_xyz(tx, ty, tz + 75, a3=A3, verbose=False)
            R.send({"T": 101, "joint": 5, "rad": CP.GRASP_ROLL, "spd": 0, "acc": 10}, wait=0.8)
            with S._final_descent():
                d = R.guarded_descent(tx, ty, tz + 8, A3, step=4.0, load_stop=90)    # stops when the cube touches
        except R.SafetyError as e:
            print(k, "skip", e); continue
        time.sleep(0.3)
        imgs = shoot_all()
        st = R.status()
        obs = {n: tags_of(letter, im) for n, im in imgs.items()}
        u2 = np.array([st["x"], st["y"]]) / math.hypot(st["x"], st["y"])
        centre = (np.array([st["x"], st["y"]]) + OFFSET * u2).tolist()
        rec.append({"centre": centre, "tip_z": st["z"], "table_z": R.table_z(st["x"], st["y"]), "descent": d, "obs": obs})
        print(k, [round(v, 1) for v in centre], {n: [t["id"] for t in o] for n, o in obs.items()}, d.get("reason"), "g", round(st["g"], 3), flush=True)
        blind = 0 if any(obs.values()) else blind + 1
        if st["g"] > max(3.0, g0 + 0.25) or blind >= 2:            # jaws closed further = cube gone; or nobody sees it
            print("DROPPED? g", round(st["g"], 3), "(start", round(g0, 3), ") blind", blind, "- stopping", flush=True)
            rec.pop() if st["g"] > max(3.0, g0 + 0.25) else None
            break
        for n, im in imgs.items():
            cv2.imwrite(os.path.join(HERE, "captures", "cubes", f"wand_{k}_{n}.jpg"), im)
        with R.grasp_mode():
            R.move_xyz(st["x"], st["y"], tz + 75, a3=A3, verbose=False)
    json.dump(rec, open(os.path.join(HERE, "logs", "cube_wand.json"), "w"), indent=1)
    return fit(rec)


def fit(rec):
    out = {}
    for name in sorted({n for r in rec for n in r["obs"]}):
        src, dst = [], []
        for r in rec:
            ts = r["obs"].get(name) or []
            if ts:
                t = max(ts, key=lambda t: t["area"])              # biggest visible tag
                src.append(t["u"]); dst.append(r["centre"])
        if len(src) < 5:
            out[name] = {"n": len(src), "accepted": False}; continue
        H, mask = cv2.findHomography(np.array(src, float), np.array(dst, float), cv2.RANSAC, 8.0)
        inl = mask.ravel().astype(bool)
        pred = cv2.perspectiveTransform(np.array(src, float)[:, None], H)[:, 0]
        err = np.linalg.norm(pred - np.array(dst), axis=1)
        out[name] = {"H_px_to_xy": H.tolist(), "n": len(src), "inliers": int(inl.sum()),
                     "rms_mm": round(float(np.sqrt((err[inl] ** 2).mean())), 1),
                     "accepted": bool(inl.sum() >= 5 and np.sqrt((err[inl] ** 2).mean()) < 10), "idx": table_cams()[name]}
        print(name, {k: v for k, v in out[name].items() if k != "H_px_to_xy"})
    out["_time"] = time.strftime("%Y-%m-%d %H:%M:%S")
    json.dump(out, open(os.path.join(HERE, "logs", "cube_homography.json"), "w"), indent=1)
    return out


if __name__ == "__main__":
    cmd = sys.argv[1]
    st = R.status(); R.seed_last_cmd(st)
    if cmd == "hold":
        R.move_xyz(230, 0, -20, a3=A3, verbose=False)
        R.send({"T": 101, "joint": 5, "rad": CP.GRASP_ROLL, "spd": 0, "acc": 10}, wait=0.8)
        S._open_to(R.g_for_width(50))
        print("jaws open ~50 mm: put the cube between the jaws, pressed against the FIXED jaw (base side), bottom level with the jaw tips")
    elif cmd == "grip":
        print(S.gripper("close"))
    elif cmd == "run":
        run(sys.argv[2] if len(sys.argv) > 2 else "A")
    elif cmd == "refit":
        fit(json.load(open(os.path.join(HERE, "logs", "cube_wand.json"))))
