import sys, time, cv2, numpy as np, kin, roarm as R
X, Y, ROLL = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
A3 = 3.0; TABLE = R.table_z(X, Y)
def grab(cam):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); return f
def teal_area(f):
    hsv = cv2.cvtColor(f[480:620, 450:650], cv2.COLOR_BGR2HSV)     # box region in cam 4
    return int((cv2.inRange(hsv, (78, 90, 90), (100, 255, 255)) > 0).sum())
def grip(g): R.send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.5)
before = grab(4); a0 = teal_area(before); cv2.imwrite("captures/pf_before.jpg", before)
R.move_xyz(X, Y, -50, a3=A3, verbose=False)
R.send({"T": 101, "joint": 5, "rad": ROLL, "spd": 0, "acc": 10}, wait=1.5); grip(1.9)
saved = R.LIMITS["z"]; R.LIMITS["z"] = (-160, saved[1]); R.SAG_CHECK = False
try:
    with R.open_serial() as s:
        st = R._query(s); z = -50; stop = None
        while z > TABLE + 5:
            z = max(z - 4, TABLE + 5); q = kin.ik(X, Y, z, A3); R.check_joints(q)
            R._send_joints(s, q); c = R._settle(s, timeout=2)
            dz = c["z"] - z; print(f"  z cmd {z:6.1f} meas {c['z']:6.1f} dz {dz:+5.1f}")
            if dz > 5: stop = c["z"]; break
    if stop is not None and stop > TABLE + 9:
        print(f"BLOCKED at z={stop:.0f} (jaw on box top?) -> abort"); R.move_xyz(X, Y, -50, a3=A3, verbose=False); raise SystemExit(2)
    g = 1.9; held = False
    while g < 3.12:
        g += 0.06; grip(g); st = R.status(); lag = g - st["g"]
        if lag > 0.08 or abs(st["tG"]) > 150: held = True; grip(st["g"] + 0.04); break
    print("grip stalled:", held, "g", round(R.status()["g"], 3))
    with R.open_serial() as s:
        for zz in np.arange(TABLE + 10, -50, 8):
            R._send_joints(s, kin.ik(X, Y, float(zz), A3)); R._settle(s, timeout=1.5)
finally:
    R.LIMITS["z"] = saved; R.SAG_CHECK = True
time.sleep(0.5); lifted = grab(4); a1 = teal_area(lifted); cv2.imwrite("captures/pf_lifted.jpg", lifted)
st = R.status()
print(f"LIFT CHECK: teal px at box spot before {a0} after {a1} -> {'BOX LIFTED' if a1 < 0.4 * a0 else 'box still on table'};  g {st['g']:.3f} loadG {st['tG']}")
