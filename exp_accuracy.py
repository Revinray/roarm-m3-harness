"""Measure T:104 commanded vs reached tip position on a small safe grid (down/back from home)."""
import json, time, roarm as R

def settle(timeout=6.0):
    prev = R.status(); t0 = time.time()
    while time.time() - t0 < timeout:
        cur = R.status()
        if max(abs(cur[k] - prev[k]) for k in "xyz") < 0.5:
            return cur, time.time() - t0
        prev = cur
    return cur, time.time() - t0

st = R.status(); R.check_health(st)
pitch, roll, grip = 0.0, st["r"], st["g"]
rows = []
for x in (340, 300):
    for z in (200, 180, 160, 140):
        R.check_target(x, 0, z)
        R.send({"T": 104, "x": x, "y": 0, "z": z, "t": pitch, "r": round(roll, 4), "g": round(grip, 4), "spd": 0.25}, wait=0.3)
        cur, dt = settle()
        R.check_health(cur)
        row = dict(cmd=(x, 0, z), got=(round(cur["x"], 1), round(cur["y"], 1), round(cur["z"], 1)),
                   err=(round(cur["x"] - x, 1), round(cur["y"], 1), round(cur["z"] - z, 1)),
                   tit=round(cur["tit"], 3), joints={k: round(cur[k], 3) for k in "bset"}, settle_s=round(dt, 1))
        print(row); rows.append(row)
json.dump(rows, open("logs/accuracy_T104.json", "w"), indent=1)
