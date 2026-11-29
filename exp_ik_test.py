import json, roarm as R
targets = [(340, 0, 150), (300, 0, 200), (320, 60, 170), (320, -60, 170), (280, 0, 120), (340, 0, 190)]
out = []
for tgt in targets:
    try:
        c = R.move_xyz(*tgt, verbose=False)
        row = dict(target=tgt, got=[round(c[k], 1) for k in "xyz"], err=c["_err_mm"])
    except R.SafetyError as e:
        row = dict(target=tgt, refused=str(e))
    print(row); out.append(row)
json.dump(out, open("logs/ik_test.json", "w"), indent=1)
