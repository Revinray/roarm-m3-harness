"""Wrist-cam calibration. Board lies flat on the table (fixed). Capture N frames from varied arm poses,
detect ChArUco corners, calibrate intrinsics, then solve hand-eye (camera pose in the tool frame) with
cv2.calibrateHandEye using the arm's FK tool poses. Usage (Windows Python):
  python calib/handeye.py capture <square_mm>   # moves the arm through look-down poses around the board
  python calib/handeye.py solve <square_mm>
"""
import json, math, os, sys, glob, cv2, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "shots")
D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
def board(sq_mm): return cv2.aruco.CharucoBoard((5, 7), sq_mm / 1000, sq_mm * 0.022 / 0.030 / 1000, D)
def tool_pose(st):
    """Tool frame in arm base frame from joints (b,s,e,t,r): rotation via simple chain; translation = tip xyz (m)."""
    import kin
    b, s, e, t, r = (st[k] for k in "bsetr")
    a3 = kin.tool_angle(s, e, t)                   # tool axis angle from vertical, in the arm's vertical plane
    Rz = lambda q: np.array([[math.cos(q), -math.sin(q), 0], [math.sin(q), math.cos(q), 0], [0, 0, 1]])
    Ry = lambda q: np.array([[math.cos(q), 0, math.sin(q)], [0, 1, 0], [-math.sin(q), 0, math.cos(q)]])
    Rx = lambda q: np.array([[1, 0, 0], [0, math.cos(q), -math.sin(q)], [0, math.sin(q), math.cos(q)]])
    Rm = Rz(b) @ Ry(a3) @ Rx(r)                    # tool z-axis = approach direction
    return Rm, np.array([st["x"], st["y"], st["z"]]) / 1000.0
def capture(sq_mm):
    import roarm as R, kin
    os.makedirs(OUT, exist_ok=True)
    poses = []
    for b in (-0.35, -0.15, 0.05, 0.25):
        for (r_, z_, a3) in ((180, 40, 2.9), (220, 20, 2.75), (160, 60, 2.95)):
            for roll in (0.0, 0.5):
                poses.append((b, r_, z_, a3, roll))
    n = 0
    for i, (b, r_, z_, a3, roll) in enumerate(poses):
        try:
            R.move_xyz(r_ * math.cos(b), r_ * math.sin(b), z_, a3=a3, verbose=False)
            R.send({"T": 101, "joint": 5, "rad": roll, "spd": 0, "acc": 10}, wait=1.2)
        except R.SafetyError as e:
            print(i, "skip", e); continue
        st = R.status()
        cap = cv2.VideoCapture(1, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
        for _ in range(8): ok, f = cap.read()
        cap.release()
        cv2.imwrite(os.path.join(OUT, f"s{i:02d}.jpg"), f); json.dump(st, open(os.path.join(OUT, f"s{i:02d}.json"), "w"))
        n += 1; print(i, "captured", round(st["x"]), round(st["y"]), round(st["z"]))
    R.send({"T": 101, "joint": 5, "rad": 0, "spd": 0, "acc": 10}, wait=1)
    print(n, "shots")
def solve(sq_mm):
    B = board(sq_mm); det = cv2.aruco.CharucoDetector(B)
    objp, imgp, Rg, tg, size = [], [], [], [], None
    for jp in sorted(glob.glob(os.path.join(OUT, "*.jpg"))):
        img = cv2.imread(jp); size = img.shape[1::-1]
        cc, ci, mc, mi = det.detectBoard(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if ci is None or len(ci) < 8: print(os.path.basename(jp), "board not found"); continue
        o, p = B.matchImagePoints(cc, ci); objp.append(o); imgp.append(p)
        st = json.load(open(jp[:-4] + ".json")); Rm, t = tool_pose(st); Rg.append(Rm); tg.append(t)
    print(len(objp), "usable views")
    rms, K, dist, rv, tv = cv2.calibrateCamera(objp, imgp, size, None, None)
    print("intrinsics rms px", round(rms, 3), "fx fy", round(K[0, 0]), round(K[1, 1]))
    Rt = [cv2.Rodrigues(r)[0] for r in rv]
    Rc2g, tc2g = cv2.calibrateHandEye(Rg, tg, Rt, tv, method=cv2.CALIB_HAND_EYE_PARK)
    print("camera in tool frame: t (mm)", np.round(tc2g.ravel() * 1000, 1))
    json.dump({"K": K.tolist(), "dist": dist.tolist(), "R_cam2tool": Rc2g.tolist(), "t_cam2tool_m": tc2g.ravel().tolist(),
               "rms_px": rms, "views": len(objp), "square_mm": sq_mm}, open(os.path.join(HERE, "wristcam.json"), "w"), indent=1)
if __name__ == "__main__":
    {"capture": capture, "solve": solve}[sys.argv[1]](float(sys.argv[2]) if len(sys.argv) > 2 else 30.0)
