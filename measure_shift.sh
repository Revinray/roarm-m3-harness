#!/usr/bin/env bash
# Measure the mints box's shift vs the teach-time front-cam frame and write pose pick_now = pick_spot + shift.
cd /home/revin/roARM-M3
NOW=$(./skill look front | python3 -c "import json,sys; print(json.load(sys.stdin)['posix_path'])")
perception/.venv/bin/python - "$NOW" <<'PY' 2>&1 | grep -E "shift|bbox|pick_now"
import sys, json, numpy as np, cv2
sys.path.insert(0, "perception"); import detect
ref = "captures/skills/front_210852.jpg"; now = sys.argv[1]
H = np.array(json.load(open("logs/homography.json"))["4"]["H_table_to_px"]); Hi = np.linalg.inv(H)
def bottom(p):
    d = [r for r in detect.detect(p, ["teal mints box"]) if r["label"].startswith("teal")]
    b = max(d, key=lambda r: r["score"])["bbox_xyxy"]; return b, np.array([(b[0] + b[2]) / 2, b[3]])
T = lambda px: cv2.perspectiveTransform(np.array([[px]], float), Hi)[0, 0]
br, pr = bottom(ref); bn, pn = bottom(now); sh = T(pn) - T(pr)
print("now bbox", [round(v) for v in bn], "shift_mm", np.round(sh, 1))
d = json.load(open("poses.json")); q = json.loads(json.dumps(d["pick_spot"]))
q["xyz"][0] += float(sh[0]); q["xyz"][1] += float(sh[1]); q["desc"] = f"pick_spot + measured box shift {sh[0]:+.1f},{sh[1]:+.1f}"
d["pick_now"] = q; json.dump(d, open("poses.json", "w"), indent=1); print("pick_now", [round(v, 1) for v in q["xyz"]])
PY
