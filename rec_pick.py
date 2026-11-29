"""Run a skill while recording cams 2 and 4 in background threads; save a frame strip of the action."""
import sys, threading, time, json, cv2, numpy as np, skills as S
frames = {2: [], 4: []}; stop = False
def rec(cam):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    t0 = time.time()
    while not stop:
        ok, f = cap.read()
        if ok: frames[cam].append((time.time() - t0, cv2.resize(f, (640, 360))))
    cap.release()
th = [threading.Thread(target=rec, args=(c,)) for c in frames]
[t.start() for t in th]; time.sleep(2.5)
res = S.SKILLS[sys.argv[1]](*sys.argv[2:]); print(json.dumps(res))
time.sleep(1.0); stop = True; [t.join() for t in th]
for cam, fr in frames.items():
    n = len(fr); idx = np.linspace(0, n - 1, 12).astype(int) if n else []
    tiles = []
    for i in idx:
        t, f = fr[i]; f = f.copy(); cv2.putText(f, f"t={t:.1f}s", (10, 30), 0, 0.9, (0, 0, 255), 2); tiles.append(f)
    if tiles:
        cv2.imwrite(f"captures/rec_cam{cam}.jpg", cv2.vconcat([cv2.hconcat(tiles[k:k+4]) for k in range(0, 12, 4)]))
    print(cam, n, "frames")
