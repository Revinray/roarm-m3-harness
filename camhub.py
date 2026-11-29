"""Camera hub: owns every webcam and fans each frame out to (1) the robot's perception and (2) a video recorder.

A Windows webcam can only be opened by one program at a time, so recording used to blind find_cubes/look. The hub
keeps each camera open, holds the latest frame, and optionally writes every frame to an MP4.

  python camhub.py                     # cameras from cameras.json (all integer indices) on 127.0.0.1:8771
  python camhub.py 0 2 3               # explicit indices

HTTP:
  GET /status                          -> cameras, fps, recording state
  GET /frame?idx=2[&after=<unix ts>]   -> JPEG of the latest frame (waits up to 3 s for one newer than `after`)
  GET /record?on=1[&tag=demo]          -> start recording all cameras to captures/rec/<time>_<tag>/cam<idx>.mp4
  GET /record?on=0                     -> stop (files are closed and playable)
  GET /mark?label=pick_ok              -> append a timestamped marker (for video editing) to markers.jsonl
"""
import json, os, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 8771
REC_FPS = 15.0


MSMF_OF = {0: 1}   # cameras.json uses DirectShow numbering; under MSMF the wrist cam (DSHOW 0) is 1 and 0 is the laptop camera


class Cam:
    def __init__(self, idx):
        self.dev = MSMF_OF.get(idx, idx)
        self.idx, self.frame, self.ts, self.n = idx, None, 0.0, 0
        self.lock = threading.Condition()
        self.writer = None; self.wlock = threading.Lock()
        self.fps = 0.0
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while True:
            cap = cv2.VideoCapture(self.dev, cv2.CAP_MSMF)       # MSMF: 26 fps; DSHOW gave 8 (and 1-2 with 3 cams)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # compressed: 3 cams share one USB hub
            cap.set(3, 1280); cap.set(4, 720); cap.set(cv2.CAP_PROP_FPS, 30)
            t0, k = time.time(), 0
            while cap.isOpened():
                ok, f = cap.read()
                if not ok:
                    break
                now = time.time(); k += 1
                if now - t0 > 2:
                    self.fps, t0, k = k / (now - t0), now, 0
                with self.lock:
                    self.frame, self.ts, self.n = f, now, self.n + 1
                    self.lock.notify_all()
                with self.wlock:
                    if self.writer is not None:
                        self.writer.write(f)
            cap.release()
            time.sleep(1.0)                                  # camera unplugged/busy: retry

    def latest(self, after=0.0, wait=3.0):
        end = time.time() + wait
        with self.lock:
            while (self.frame is None or self.ts < after) and time.time() < end:
                self.lock.wait(timeout=0.2)
            return self.frame, self.ts


CAMS = {}
REC = {"dir": None, "since": None}


def start_rec(tag):
    d = os.path.join(HERE, "captures", "rec", time.strftime("%Y%m%d_%H%M%S") + (f"_{tag}" if tag else ""))
    os.makedirs(d, exist_ok=True)
    for idx, c in CAMS.items():
        f, _ = c.latest(wait=1.0)
        if f is None:
            continue
        h, w = f.shape[:2]
        fps = round(c.fps) if c.fps > 3 else REC_FPS
        with c.wlock:
            c.writer = cv2.VideoWriter(os.path.join(d, f"cam{idx}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
    REC.update(dir=d, since=time.time())
    return d


def stop_rec():
    for c in CAMS.values():
        with c.wlock:
            if c.writer is not None:
                c.writer.release(); c.writer = None
    d = REC["dir"]; REC.update(dir=None, since=None)
    return d


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        b = json.dumps(obj).encode()
        self.send_response(code); self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path); q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == "/status":
            return self._json({"ok": True, "cams": {i: {"fps": round(c.fps, 1), "frames": c.n,
                               "age_s": round(time.time() - c.ts, 2) if c.ts else None} for i, c in CAMS.items()},
                               "recording": REC["dir"], "since": REC["since"]})
        if u.path == "/frame":
            c = CAMS.get(int(q.get("idx", -1)))
            if not c:
                return self._json({"ok": False, "error": "unknown camera"}, 404)
            f, ts = c.latest(after=float(q.get("after", 0)))
            if f is None:
                return self._json({"ok": False, "error": "no frame"}, 503)
            ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 92])
            self.send_response(200); self.send_header("Content-Type", "image/jpeg")
            self.send_header("X-Frame-Ts", f"{ts:.3f}"); self.send_header("Content-Length", str(len(jpg)))
            self.end_headers(); self.wfile.write(jpg.tobytes()); return
        if u.path == "/record":
            if q.get("on") == "1":
                if REC["dir"]:
                    stop_rec()
                return self._json({"ok": True, "dir": start_rec(q.get("tag", ""))})
            return self._json({"ok": True, "stopped": stop_rec()})
        if u.path == "/mark":
            d = REC["dir"] or os.path.join(HERE, "captures", "rec")
            os.makedirs(d, exist_ok=True)
            m = {"t": time.time(), "since_rec_s": round(time.time() - REC["since"], 2) if REC["since"] else None,
                 "label": q.get("label", "")}
            open(os.path.join(d, "markers.jsonl"), "a").write(json.dumps(m) + "\n")
            return self._json({"ok": True, **m})
        self._json({"ok": False, "error": "unknown path"}, 404)


if __name__ == "__main__":
    idxs = [int(a) for a in sys.argv[1:]]
    if not idxs:
        c = json.load(open(os.path.join(HERE, "cameras.json")))
        idxs = sorted({v for k, v in c.items() if not k.startswith("_") and isinstance(v, int)})
    for i in idxs:
        CAMS[i] = Cam(i)
    print(f"camhub on 127.0.0.1:{PORT} cameras {idxs}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
