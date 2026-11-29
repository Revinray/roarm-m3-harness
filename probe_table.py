"""Find table height by touch: descend in 4 mm steps at (x,y) with tool pointing down until the measured tip
stops following (z_meas - z_cmd > 4 mm) or a joint load jumps; then retreat. Returns contact z."""
import sys, json, time, kin, roarm as R
def probe(x, y, a3=3.0, z0=-40, zmin=-160, on_contact=None):
    import os
    saved = R.LIMITS["z"]; R.LIMITS["z"] = (zmin, saved[1]); R.SAG_CHECK = False
    try:
        with R.grasp_mode():
            R.move_xyz(x, y, z0, a3=a3, verbose=False)
        with R.open_serial() as s:
            st = R._query(s); base = {k: st["t" + k] for k in "SET"}
            z = z0; contact = None; hits = 0; first = True
            while z > zmin:
                z -= 4
                q = kin.ik(x, y, z, a3); R.check_joints(q)
                R._send_joints(s, q); c = R._settle(s, timeout=2)
                dz = c["z"] - z; L = {k: c["t" + k] for k in "SET"}; jump = max(abs(L[k] - base[k]) for k in L)
                print(f"  cmd z={z:5.0f} meas z={c['z']:7.1f} dz={dz:+5.1f} loads {L} jump {jump}")
                if first:      # re-baseline after the first step (folded elbow loads shift when motion starts)
                    base = L; first = False; continue
                hits = hits + 1 if (dz > 4 or jump > 120) else 0
                if hits >= 2:
                    contact = c["z"]
                    if on_contact: on_contact(c)
                    break
            q = kin.ik(x, y, z0, a3); R._send_joints(s, q); R._settle(s)
        return contact
    finally:
        R.LIMITS["z"] = saved; R.SAG_CHECK = True
if __name__ == "__main__":
    z0 = float(next((a[3:] for a in sys.argv[1:] if a.startswith("z0=")), -40))
    zmin = float(next((a[5:] for a in sys.argv[1:] if a.startswith("zmin=")), -160))
    pts = [tuple(map(float, a.split(","))) for a in sys.argv[1:] if "=" not in a]
    res = []
    for x, y in pts:
        print(f"probe at ({x},{y})"); cz = probe(x, y, z0=z0, zmin=zmin); print("  CONTACT z =", cz); res.append([x, y, cz])
    json.dump(res, open("logs/touch_probe_last.json", "w")); print(json.dumps(res))
