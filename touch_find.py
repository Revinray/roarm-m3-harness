"""Find a cube's true centre BY TOUCH (no cameras): closed jaws, guarded descents to table+20 mm along two lines
through a guess. Touches that stop near the cube top (table+32) are ON the cube. Edges -> centre (±~4 mm).
usage: touch_find.py x y [half_span_mm] [step_mm]   -> prints JSON, appends to logs/touch_find.jsonl
"""
import sys, json, math, time
import numpy as np
import roarm as R, skills as S

A3 = 3.05
CUBE = 32.0


def touch(x, y):
    tz = R.table_z(x, y)
    with R.grasp_mode():
        R.move_xyz(x, y, tz + CUBE + 25, a3=A3, verbose=False)
        r = R.guarded_descent(x, y, tz + 20.0, A3, step=4.0, load_stop=90)
        hit = (not r["reached"]) and r["z"] > tz + 22
        R.move_xyz(x, y, tz + CUBE + 25, a3=A3, verbose=False)
    return hit, r


def scan(c, d, half, step):
    hits = []
    for s in np.arange(-half, half + 0.1, step):
        p = np.array(c) + s * np.array(d)
        try:
            h, r = touch(*p)
        except R.SafetyError as e:
            h, r = None, {"error": str(e)}
        hits.append((float(s), h, r.get("z")))
        print(f"  {s:+5.0f} -> {'CUBE' if h else ('-' if h is False else 'skip')}  z={r.get('z')}", flush=True)
    on = [s for s, h, _ in hits if h]
    if not on:
        return None, hits
    return (min(on) + max(on)) / 2, hits


if __name__ == "__main__":
    x, y = float(sys.argv[1]), float(sys.argv[2])
    half = float(sys.argv[3]) if len(sys.argv) > 3 else 32
    step = float(sys.argv[4]) if len(sys.argv) > 4 else 8
    st = R.status(); R.seed_last_cmd(st)
    R.send({"T": 101, "joint": 6, "rad": 3.1, "spd": 0, "acc": 10}, wait=0.6)
    # (no _rise_if_low: its 85 mm lift at this tool angle exceeds the wrist limit; touch() starts 25 mm above the cube)
    c = [x, y]
    out = {"guess": c}
    for axis, d in (("x", (1, 0)), ("y", (0, 1)), ("x2", (1, 0))):
        print(axis, c, flush=True)
        m, hits = scan(c, d, half, step)
        out[axis] = hits
        if m is None:
            out["error"] = f"no contact along {axis}"; break
        c = [c[0] + m * d[0], c[1] + m * d[1]]
        if axis == "y":
            half, step = 24, 6                                   # refine x once more through the corrected centre
    out["centre"] = [round(c[0], 1), round(c[1], 1)]
    out["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
    open("logs/touch_find.jsonl", "a").write(json.dumps(out) + "\n")
    print(json.dumps({"centre": out["centre"], "guess": out["guess"], "error": out.get("error")}))
