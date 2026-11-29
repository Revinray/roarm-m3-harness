"""Rotate base in steps at a hover pose, colour-check wrist cam (cam 1) for the teal box each step."""
import math, sys, json, cv2, numpy as np, roarm as R
from find_color import find
kv = dict(a.split("=") for a in sys.argv[1:] if "=" in a)
r, z, a3 = float(kv.get("r", 200)), float(kv.get("z", 110)), float(kv.get("a3", 2.6))
angs = [float(a) for a in sys.argv[1:] if "=" not in a]
hits = []
for b in angs:
    try: c = R.move_xyz(r*math.cos(b), r*math.sin(b), z, a3=a3, verbose=False)
    except R.SafetyError as e: print(f"b={b:+.2f} refused: {e}"); continue
    cap = cv2.VideoCapture(1, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); p = f"captures/cams/scan_b{b:+.2f}.jpg"; cv2.imwrite(p, f)
    bb = find(f, min_area=800)
    print(f"b={b:+.2f} tip ({c['x']:.0f},{c['y']:.0f},{c['z']:.0f}) teal: {bb[:5] if bb else None}")
    if bb: hits.append((b, bb))
print("HITS", json.dumps(hits))
