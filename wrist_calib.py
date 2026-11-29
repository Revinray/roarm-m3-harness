"""Calibrate the wrist camera's VIEW pose against a cube that stays put.

At a fixed viewing configuration (tool angle VIEW_A3, tip height table+32+VIEW_CLEAR, wrist roll VIEW_ROLL) the camera is
rigid in the arm's radial frame, so an affine map  pixel -> (d_radial, d_tangential) offset of the seen point from the
tip  holds for any base angle. With the cube at unknown P and tips T_i (base angle b_i):
    Rot(-b_i) P - A u_i - c = Rot(-b_i) T_i          (linear in P, A, c)
Then roll the wrist by +ROLL_TEST and measure which way the tag turns in the image -> sign k of jaw rotation.
Writes logs/wrist_view.json. usage: wrist_calib.py <cube_x> <cube_y> [cube_letter]
"""
import sys, json, math, os, time
import numpy as np, cv2
import roarm as R, cubes

VIEW_A3, VIEW_CLEAR, VIEW_ROLL, ROLL_TEST = 3.0, 70.0, 0.0, 0.3
VIEW_BACK, VIEW_SIDE = 61.0, 20.0                     # tip sits this far inward / +b of the target to centre it


def rot(b):
    c, s = math.cos(b), math.sin(b)
    return np.array([[c, -s], [s, c]])


def view_tip(P, back=VIEW_BACK, side=VIEW_SIDE):
    u = np.array(P) / np.linalg.norm(P); t = np.array([-u[1], u[0]])
    return np.array(P) - back * u + side * t


def tag_obs(cube, frame):
    c, ids, _ = cubes._DET.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    best = None
    if ids is not None:
        for cc, i in zip(c, ids.ravel()):
            if int(i) // 6 != cubes.NAMES.index(cube):
                continue
            p = cc.reshape(4, 2); a = cv2.contourArea(p.astype(np.float32))
            if best is None or a > best[0]:
                best = (a, int(i), p)
    if best is None:
        return None
    a, i, p = best; e = p[1] - p[0]
    return {"id": i, "u": p.mean(0).tolist(), "ang": math.degrees(math.atan2(e[1], e[0])), "area": a}


def shoot(x, y, roll=VIEW_ROLL):
    z = R.table_z(x, y) + cubes.CUBE_MM + VIEW_CLEAR
    R.move_xyz(x, y, z, a3=VIEW_A3, verbose=False)
    R.send({"T": 101, "joint": 5, "rad": roll, "spd": 0, "acc": 10}, wait=1.2)
    R.send({"T": 114, "led": 40}, wait=0.6)            # settle: frames grabbed right after the move were motion-blurred
    f = cubes.grab(1, 15)
    R.send({"T": 114, "led": 0}, wait=0.1)
    return R.status(), f


if __name__ == "__main__":
    P0 = np.array([float(sys.argv[1]), float(sys.argv[2])]); cube = sys.argv[3] if len(sys.argv) > 3 else "A"
    st = R.status(); R.seed_last_cmd(st)
    T0 = view_tip(P0); u = T0 / np.linalg.norm(T0); t = np.array([-u[1], u[0]])
    rows, rhs, obs = [], [], []
    os.makedirs("captures/cubes", exist_ok=True)
    for k, (dr, dt) in enumerate([(0, 0), (10, 0), (-10, 0), (0, 10), (0, -10), (8, 8), (-8, -8), (8, -8), (-8, 8)]):
        T = T0 + dr * u + dt * t
        st, f = shoot(*T)
        cv2.imwrite(f"captures/cubes/wcal_{k}.jpg", f)
        o = tag_obs(cube, f)
        print(k, [round(st[q], 1) for q in "xyz"], o and {kk: (round(v, 1) if isinstance(v, float) else v) for kk, v in o.items()})
        if not o:
            continue
        b = st["b"]; Rm = rot(-b); Tm = np.array([st["x"], st["y"]]); uu = np.array(o["u"])
        # P is NOT observable from small base changes (degenerate with c): fix P = P0 (front cam), fit A(4), c(2)
        d = Rm @ (P0 - Tm)
        rows.append([uu[0], uu[1], 0, 0, 1, 0]); rhs.append(d[0])
        rows.append([0, 0, uu[0], uu[1], 0, 1]); rhs.append(d[1])
        obs.append({"tip": Tm.tolist(), "b": b, **o})
    if len(obs) < 4:
        sys.exit(f"only {len(obs)} views saw cube {cube}")
    sol, res, *_ = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)
    P, A, c = P0, sol[:4].reshape(2, 2), sol[4:]
    pred = np.array(rows) @ sol - np.array(rhs)
    print("P", P.round(1), "A", A.round(4).tolist(), "c", c.round(1), "rms mm", round(float(np.sqrt((pred ** 2).mean())), 2))
    # roll sign: image angle change for a +ROLL_TEST roll at the first view
    st0, f0 = shoot(*T0, roll=VIEW_ROLL); o0 = tag_obs(cube, f0)
    st1, f1 = shoot(*T0, roll=VIEW_ROLL + ROLL_TEST); o1 = tag_obs(cube, f1)
    R.send({"T": 101, "joint": 5, "rad": VIEW_ROLL, "spd": 0, "acc": 10}, wait=1.0)
    d_img = None
    if o0 and o1:
        d_img = ((o1["ang"] - o0["ang"] + 45) % 90) - 45
    detA = float(np.linalg.det(A))
    k = None if d_img is None else (-1.0 if d_img * np.sign(detA) > 0 else 1.0)
    print("roll test: image angle change", d_img, "det A", round(detA, 5), "-> jaw angle = b + pi/2 + k*roll, k =", k)
    out = {"view_a3": VIEW_A3, "view_clear": VIEW_CLEAR, "view_roll": VIEW_ROLL, "view_back": VIEW_BACK, "view_side": VIEW_SIDE,
           "A": A.tolist(), "c": c.tolist(), "P_fit": P.tolist(), "P_front": P0.tolist(),
           "rms_mm": float(np.sqrt((pred ** 2).mean())), "roll_k": k, "roll_test_img_deg": d_img,
           "n": len(obs), "obs": obs, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    json.dump(out, open("logs/wrist_view.json", "w"), indent=1)
    print("saved logs/wrist_view.json")
