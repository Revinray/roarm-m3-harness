"""Record cameras for a fixed time (e.g. while the HTTP server runs an L2 skill): rec_for.py TAG SECONDS [CAMS=2,3,4]
-> captures/rec_<TAG>_cam<N>.jpg (8-frame contact sheets, 4 per row)."""
import sys, threading, time, cv2, numpy as np
tag, secs = sys.argv[1], float(sys.argv[2]); cams = [int(c) for c in (sys.argv[3] if len(sys.argv) > 3 else "2,3,4").split(",")]
frames = {c: [] for c in cams}; stop = False
def rec(cam):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720); t0 = time.time()
    while not stop:
        ok, f = cap.read()
        if ok: frames[cam].append((time.time() - t0, cv2.resize(f, (480, 270))))
    cap.release()
th = [threading.Thread(target=rec, args=(c,)) for c in cams]; [t.start() for t in th]
time.sleep(secs); stop = True; [t.join() for t in th]
for cam, fr in frames.items():
    if not fr: continue
    idx = np.linspace(0, len(fr) - 1, 12).astype(int); tiles = []
    for i in idx:
        t, f = fr[i]; f = f.copy(); cv2.putText(f, f"{t:.1f}s", (8, 24), 0, 0.7, (0, 0, 255), 2); tiles.append(f)
    cv2.imwrite(f"captures/rec_{tag}_cam{cam}.jpg", cv2.vconcat([cv2.hconcat(tiles[k:k+4]) for k in (0, 4, 8)]))
    print(f"captures/rec_{tag}_cam{cam}.jpg", len(fr), "frames")
