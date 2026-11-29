import time, roarm as R
def settle(timeout=6.0):
    prev = R.status(); t0 = time.time()
    while time.time() - t0 < timeout:
        time.sleep(0.4); cur = R.status()
        if max(abs(cur[k] - prev[k]) for k in "xyz") < 0.3: return cur
        prev = cur
    return cur
st = R.status(); r, g = round(st["r"], 4), round(st["g"], 4)
def go(x, z, label):
    R.send({"T": 104, "x": x, "y": 0, "z": z, "t": 0, "r": r, "g": g, "spd": 0.25}, wait=0.3)
    c = settle(); R.check_health(c)
    print(f"{label:22s} cmd z={z}  got x={c['x']:.1f} y={c['y']:.1f} z={c['z']:.1f}  e={c['e']:.3f} s={c['s']:.3f} t={c['t']:.3f}")
go(300, 200, "from below (140->200)")
go(300, 200, "resend same")
time.sleep(3); c = R.status(); print(f"{'after +3s':22s} got z={c['z']:.1f}")
go(300, 160, "down to 160")
go(300, 200, "up again to 200")
go(300, 240, "up to 240")
go(300, 200, "from above (240->200)")
