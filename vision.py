"""Find the white tape marker on the gripper tip in a webcam frame."""
import sys, json, cv2, numpy as np

def find_tape(img, roi=None, min_area=40, max_area=4000):
    """Return (u, v, area) of the best white-tape blob, or None. roi=(u0,v0,u1,v1) limits the search."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # tape reads as warm off-white (H≈25–30, S≲30, V≈160–185); screen behind is cool lavender (H≈117)
    mask = cv2.inRange(hsv, (10, 0, 140), (45, 45, 215))
    if roi:
        m2 = np.zeros_like(mask); u0, v0, u1, v1 = roi; m2[v0:v1, u0:u1] = mask[v0:v1, u0:u1]; mask = m2
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, cent = cv2.connectedComponentsWithStats(mask)
    best = None
    for i in range(1, n):
        a = stats[i, cv2.CC_STAT_AREA]
        if min_area <= a <= max_area:
            # prefer compact blobs (tape patch), penalise long thin ones (screen glare, wall edges)
            w, h = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
            fill = a / float(w * h)
            score = a * fill
            if best is None or score > best[3]:
                best = (float(cent[i][0]), float(cent[i][1]), int(a), score)
    return None if best is None else best[:3]

CAL = None


def predict_px(x, z):
    """Predict pixel of a tip at arm (x, z) using logs/cam_cal.json (rough, ±15 px)."""
    global CAL
    import os
    if CAL is None:
        CAL = np.array(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs", "cam_cal.json")))["M"])
    u, v = np.array([x, z, 1.0]) @ CAL
    return float(u), float(v)


def find_tip(img, x, z, half=90):
    """Find the tape near where the calibration predicts the tip (x, z mm). Returns (u, v, area) or None."""
    u, v = predict_px(x, z)
    h, w = img.shape[:2]
    roi = (max(0, int(u - half)), max(0, int(v - half)), min(w, int(u + half)), min(h, int(v + half)))
    return find_tape(img, roi, min_area=15, max_area=1500)


if __name__ == "__main__":
    img = cv2.imread(sys.argv[1])
    roi = tuple(map(int, sys.argv[2].split(","))) if len(sys.argv) > 2 else None
    r = find_tape(img, roi)
    print(json.dumps(r))
    if r and len(sys.argv) > 3:
        cv2.circle(img, (int(r[0]), int(r[1])), 14, (0, 0, 255), 2); cv2.imwrite(sys.argv[3], img)
