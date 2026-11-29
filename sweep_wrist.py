import math, sys, cv2, numpy as np, roarm as R
kv = dict(a.split("=") for a in sys.argv[1:] if "=" in a)
r, z, a3 = float(kv.get("r", 240)), float(kv.get("z", 110)), float(kv.get("a3", 2.6))
angs = [float(a) for a in sys.argv[1:] if "=" not in a] or [-0.8, -0.4, 0.4, 0.8]
ims = []
for b in angs:
    try:
        c = R.move_xyz(r*math.cos(b), r*math.sin(b), z, a3=a3, verbose=False)
    except R.SafetyError as e:
        print(b, "refused", e); continue
    cap = cv2.VideoCapture(1, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(10): ok, f = cap.read()
    cap.release(); cv2.imwrite(f"captures/cams/sweep_b{b:+.1f}.jpg", f)
    im = cv2.resize(f, (640, 360)); cv2.putText(im, f"b={b:+.1f}", (10, 40), 0, 1.3, (0, 0, 255), 3); ims.append(im)
    print(b, "at", round(c["x"]), round(c["y"]), round(c["z"]))
while len(ims) % 2: ims.append(np.zeros_like(ims[0]))
cv2.imwrite("captures/cams/sweep.jpg", cv2.vconcat([cv2.hconcat(ims[k:k+2]) for k in range(0, len(ims), 2)]))
