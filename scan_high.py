"""High look-down scan: home-like arm with wrist tilted down; sweep base; colour-check wrist cam."""
import sys, json, cv2, kin, roarm as R
from find_color import find
s_, e_, t_ = [float(v) for v in sys.argv[1:4]]
angs = [float(a) for a in sys.argv[4:]]
hits = []
for b in angs:
    q = [b, s_, e_, t_]
    try: c = R.move_joints(q, verbose=False)
    except R.SafetyError as e: print(f"b={b:+.2f} refused: {e}"); continue
    cap = cv2.VideoCapture(1, cv2.CAP_DSHOW); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(8): ok, f = cap.read()
    cap.release(); p = f"captures/cams/high_b{b:+.2f}.jpg"; cv2.imwrite(p, f)
    bb = find(f, min_area=800)
    print(f"b={b:+.2f} tip ({c['x']:.0f},{c['y']:.0f},{c['z']:.0f}) tool {kin.tool_angle(c['s'],c['e'],c['t']):.2f} teal: {bb[:5] if bb else None}")
    if bb: hits.append((b, bb))
print("HITS", json.dumps(hits))
