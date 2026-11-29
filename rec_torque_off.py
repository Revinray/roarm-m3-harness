import cv2, time, threading, json, os, roarm as R
frames = []; stop = False
def cam():
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(10): cap.read()
    t0 = time.time()
    while not stop:
        ok, f = cap.read()
        if ok: frames.append((time.time() - t0, f))
    cap.release()
th = threading.Thread(target=cam); th.start(); time.sleep(2.0)
feed = []
with R.open_serial() as s:
    t_off = time.time()
    s.write(b'{"T":210,"cmd":0}\n')
    while time.time() - t_off < 5.0:
        q = R._query(s, tries=1, window=0.4)
        if q: feed.append((round(time.time() - t_off, 2), round(q["x"]), round(q["y"]), round(q["z"]), round(q["s"], 2), round(q["e"], 2), round(q["t"], 2)))
stop = True; th.join()
os.makedirs("captures/fold", exist_ok=True)
step = max(1, len(frames) // 8)
for i, (t, f) in enumerate(frames[::step][:8]):
    cv2.imwrite(f"captures/fold/f{i}.jpg", f)
tiles = [cv2.resize(f, (640, 360)) for _, f in frames[::step][:8]]
while len(tiles) < 8: tiles.append(tiles[-1] * 0)
cv2.imwrite("captures/fold_sheet.jpg", cv2.vconcat([cv2.hconcat(tiles[i:i+2]) for i in range(0, 8, 2)]))
print(f"{len(frames)} frames; feedback after torque off (t, x, y, z, s, e, t):")
for r in feed: print(" ", r)
