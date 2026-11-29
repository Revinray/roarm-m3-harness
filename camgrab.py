"""One way to get a camera frame: from the camera hub (camhub.py) if it runs, else by opening the webcam directly.

The hub owns each webcam, so many readers (perception + video recording) can share it. Frames are requested with
`after=now`, so a caller never gets a frame captured before its request (matters right after an arm move).
"""
import time, json, urllib.request
import numpy as np, cv2

HUB = "http://127.0.0.1:8771"


def hub_up(timeout=0.5):
    try:
        return json.loads(urllib.request.urlopen(HUB + "/status", timeout=timeout).read()).get("ok", False)
    except Exception:
        return False


def grab(idx, n=8, settle=0.15):
    """BGR frame from camera index `idx`, or None."""
    t = time.time() + settle
    try:
        data = urllib.request.urlopen(f"{HUB}/frame?idx={int(idx)}&after={t:.3f}", timeout=4).read()
        f = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if f is not None:
            return f
    except Exception:
        pass
    cap = cv2.VideoCapture(int(idx), cv2.CAP_DSHOW)
    if not cap.isOpened():
        return None
    cap.set(3, 1280); cap.set(4, 720)
    ok, f = False, None
    for _ in range(n):
        ok, f = cap.read()
    cap.release()
    return f if ok else None
