"""Table-plane homography per camera: arm (x,y) on the table <-> pixel. Hand-labelled touch contacts."""
import json, sys, numpy as np, cv2
LABELS = {  # cam: [(table_x, table_y, u, v), ...]  from captures/touch/sheet_cam*.jpg
    4: [(209.0, 0.3, 573, 592), (174.8, 119.9, 680, 680), (131.4, -166.3, 712, 536), (161.5, 50.6, 720, 632),
        (204.0, -51.4, 576, 560), (118.9, 151.4, 920, 691)],
}
out = {}
for cam, pts in LABELS.items():
    P = np.array(pts, float); H, mask = cv2.findHomography(P[:, :2], P[:, 2:], 0)
    pred = cv2.perspectiveTransform(P[:, None, :2], H)[:, 0]; err = np.linalg.norm(pred - P[:, 2:], axis=1)
    print(f"cam {cam}: reproj err px {np.round(err, 1)}  rms {np.sqrt((err**2).mean()):.1f}")
    out[cam] = {"H_table_to_px": H.tolist()}
    Hi = np.linalg.inv(H)
    for name, (u, v) in {"box bottom-centre": (550, 548), "box left": (512, 545), "box right": (590, 548)}.items():
        x, y = cv2.perspectiveTransform(np.array([[[u, v]]], float), Hi)[0, 0]
        print(f"   {name:18s} px({u},{v}) -> table ({x:.0f}, {y:.0f})")
json.dump(out, open("logs/homography.json", "w"), indent=1)
