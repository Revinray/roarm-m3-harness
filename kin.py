"""Kinematics for the RoArm-M3 fitted from firmware feedback (see fit_fk.py, logs/fk_fit.json).

Planar chain in the arm's vertical plane (angles measured from vertical, rad):
  r = L1 sin s + L2 sin(s+e+o2) + L3 sin(s+e+t+o3) + r0,   z = same with cos + z0
  x = r cos b, y = r sin b
'a3' = s+e+t+o3 = absolute tool angle from vertical (home ≈ 1.75, i.e. tip pointing slightly down).
"""
import json
import math
import os

_P = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs", "fk_fit.json")))["params"]
L1, L2, L3, O2, O3, R0, Z0 = _P


def fk(b, s, e, t):
    a2, a3 = s + e + O2, s + e + t + O3
    r = L1 * math.sin(s) + L2 * math.sin(a2) + L3 * math.sin(a3) + R0
    z = L1 * math.cos(s) + L2 * math.cos(a2) + L3 * math.cos(a3) + Z0
    return r * math.cos(b), r * math.sin(b), z


def tool_angle(s, e, t):
    return s + e + t + O3


def ik(x, y, z, a3):
    """Return (b, s, e, t) reaching tip (x,y,z) with absolute tool angle a3. Raises ValueError if unreachable."""
    b = math.atan2(y, x)
    r = math.hypot(x, y)
    rw = r - R0 - L3 * math.sin(a3)
    zw = z - Z0 - L3 * math.cos(a3)
    d2 = rw * rw + zw * zw
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1.0 <= c <= 1.0:
        raise ValueError(f"unreachable: wrist point at {math.sqrt(d2):.0f} mm")
    delta = math.acos(c)                      # elbow-down/forward branch (e ≈ +1.6 at home)
    gamma = math.atan2(rw, zw)
    s = gamma - math.atan2(L2 * math.sin(delta), L1 + L2 * math.cos(delta))
    e = delta - O2
    t = a3 - s - e - O3
    return b, s, e, t


if __name__ == "__main__":   # self-test: fk(ik(p)) == p
    import random
    worst = 0.0
    for _ in range(2000):
        b, s, e, t = random.uniform(-0.5, 0.5), random.uniform(-0.3, 0.4), random.uniform(1.3, 2.4), random.uniform(-0.8, 0.8)
        p = fk(b, s, e, t)
        q = ik(*p, tool_angle(s, e, t))
        worst = max(worst, max(abs(u - v) for u, v in zip(fk(*q), p)))
    print(f"round-trip worst error {worst:.2e} mm")
