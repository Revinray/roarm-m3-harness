"""Record cams 2 & 4 while running motions.<action>(**params) or a skill; writes captures/rec_<tag>_cam<N>.jpg."""
import sys, json, threading, time, cv2, numpy as np
kind, name = sys.argv[1], sys.argv[2]; params = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
import os
frames = {int(c): [] for c in os.environ.get("REC_CAMS", "2,3,4").split(",")}   # REC_CAMS=1 while a skill needs cams 2-4 (scene checks)
stop = False
def rec(cam):
    cap = cv2.VideoCapture(cam, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720); t0 = time.time()
    while not stop:
        ok, f = cap.read()
        if ok: frames[cam].append((time.time() - t0, cv2.resize(f, (480, 270))))
    cap.release()
th = [threading.Thread(target=rec, args=(c,)) for c in frames]; [t.start() for t in th]; time.sleep(2.5)
t0 = time.time()
if kind == "motion":
    import motions; fn = motions.ACTIONS[name][0]; res = fn(**params)
else:
    import skills; res = skills.SKILLS[name](*params) if isinstance(params, list) else skills.SKILLS[name](**params)
dt = time.time() - t0; time.sleep(1); stop = True; [t.join() for t in th]
out = {k: v for k, v in (res or {}).items() if k not in ("poses_visited", "trace")} if isinstance(res, dict) else res
print(json.dumps({"action": name, "secs": round(dt, 1), "result": out})[:600])
for cam, fr in frames.items():
    if not fr: continue
    idx = np.linspace(0, len(fr) - 1, 8).astype(int); tiles = []
    for i in idx:
        t, f = fr[i]; f = f.copy(); cv2.putText(f, f"{t:.1f}s", (8, 24), 0, 0.7, (0, 0, 255), 2); tiles.append(f)
    cv2.imwrite(f"captures/rec_{name}_cam{cam}.jpg", cv2.vconcat([cv2.hconcat(tiles[:4]), cv2.hconcat(tiles[4:])]))
