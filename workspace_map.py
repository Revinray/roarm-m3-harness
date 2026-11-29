"""Compute reachable (x,z) at y=0 inside LIMITS & JOINT_RANGE for a few tool angles (no motion)."""
import math, roarm as R, kin
angles = {"level(1.57)": math.pi/2, "home(1.75)": 1.75, "45down(2.36)": 2.36, "down(3.14)": math.pi}
xs = range(120, 401, 20); zs = range(60, 331, 20)
summary = {}
for name, a3 in angles.items():
    grid = []
    for z in reversed(zs):
        row = ""
        for x in xs:
            try:
                q = kin.ik(x, 0, z, a3); R.check_joints(q); row += "#"
            except Exception: row += "."
        grid.append(f"z={z:3d} {row}")
    summary[name] = grid
    print(f"\n{name}   x from 120 to 400 step 20 ->"); print("\n".join(grid))
