"""Find the teal mints box by colour in a set of camera frames. Prints bbox per camera; writes annotated sheet."""
import sys, json, cv2, numpy as np
TEAL = ((80, 120, 110), (98, 255, 255))        # teal box: saturated + bright (excludes dark-blue curtain, most screens)
def find(img, lo=TEAL[0], hi=TEAL[1], min_area=400):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, lo, hi)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    best = None
    for i in range(1, n):
        a = st[i, cv2.CC_STAT_AREA]
        if a >= min_area and (best is None or a > best[4]):
            best = (int(st[i,0]), int(st[i,1]), int(st[i,2]), int(st[i,3]), int(a), [float(c) for c in cen[i]])
    return best
if __name__ == "__main__":
    tag = sys.argv[1]; cams = [int(c) for c in sys.argv[2:]] or [1, 2, 3, 4]
    out = {}; ims = []
    for c in cams:
        im = cv2.imread(f"captures/cams/{tag}_cam{c}.jpg"); b = find(im); out[c] = b
        if b: cv2.rectangle(im, (b[0], b[1]), (b[0]+b[2], b[1]+b[3]), (0, 0, 255), 4)
        s = cv2.resize(im, (640, 360)); cv2.putText(s, f"cam {c}: {'FOUND' if b else '-'}", (10, 40), 0, 1.2, (0, 0, 255), 3); ims.append(s)
    while len(ims) % 2: ims.append(np.zeros_like(ims[0]))
    cv2.imwrite(f"captures/cams/{tag}_teal.jpg", cv2.vconcat([cv2.hconcat(ims[k:k+2]) for k in range(0, len(ims), 2)]))
    print(json.dumps(out))
