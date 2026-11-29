"""Grab one frame from each camera index given (default 1-4) -> captures/cams/<tag>_cam<i>.jpg + contact sheet."""
import sys, cv2, numpy as np
tag = sys.argv[1] if len(sys.argv) > 1 else "now"
idx = [int(a) for a in sys.argv[2:]] or [1, 2, 3, 4]
ims = []
for i in idx:
    cap = cv2.VideoCapture(i, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    ok, f = False, None
    for _ in range(12): ok, f = cap.read()
    cap.release()
    if not ok: f = np.zeros((720, 1280, 3), np.uint8)
    cv2.imwrite(f"captures/cams/{tag}_cam{i}.jpg", f)
    im = cv2.resize(f, (640, 360)); cv2.putText(im, f"cam {i}", (10, 40), 0, 1.3, (0, 0, 255), 3); ims.append(im)
while len(ims) % 2: ims.append(np.zeros_like(ims[0]))
cv2.imwrite(f"captures/cams/{tag}_all.jpg", cv2.vconcat([cv2.hconcat(ims[k:k+2]) for k in range(0, len(ims), 2)]))
print(f"captures/cams/{tag}_all.jpg")
