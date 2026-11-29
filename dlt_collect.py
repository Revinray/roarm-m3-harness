import json, roarm as R, vision as V, cv2
targets = [(300,-100,150),(300,100,150),(250,0,60),(350,50,250),(220,-90,40),(250,110,40),(320,-60,90),(220,60,200),(300,0,120),(260,-40,230),(340,90,100),(200,0,150)]
rows = []
for i, t in enumerate(targets):
    import kin
    c = None
    for a3 in (1.75, 2.2, 2.6, 3.0, 1.45):
        try:
            q = kin.ik(*t, a3); R.check_pose(q)
        except (ValueError, R.SafetyError):
            continue
        try:
            c = R.move_xyz(*t, a3=a3, verbose=False); break
        except R.SafetyError:
            continue
    if c is None:
        print(t, "no feasible tool angle"); continue
    p = f"captures/dlt/p{i}.jpg"; R.snap(p)
    im = cv2.imread(p); u0, v0 = V.predict_px(c["x"], c["z"])
    det = V.find_tape(im, (max(0,int(u0-160)), max(0,int(v0-160)), min(1280,int(u0+160)), min(720,int(v0+160))), min_area=15, max_area=1500)
    rows.append({"xyz": [round(c[k],1) for k in "xyz"], "det": det, "img": p})
    print(i, rows[-1]["xyz"], "det", None if det is None else (round(det[0]), round(det[1]), det[2]))
    if det:
        cv2.circle(im, (int(det[0]), int(det[1])), 12, (0,0,255), 2)
        cv2.imwrite(p.replace(".jpg","_d.jpg"), im)
json.dump(rows, open("logs/dlt_points.json","w"), indent=1)
