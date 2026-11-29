import json, time, roarm as R, vision as V, cv2
X, Y, A3 = 238, -15, 3.0
def grip(g): R.send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.6)
def loads(c): return {k: c["t" + k] for k in "SET"}
base = loads(R.status()); print("baseline", base)
def descend(zs, grasp=False):
    for z in zs:
        if grasp:
            with R.grasp_mode(): c = R.move_xyz(X, Y, z, a3=A3, verbose=False)
        else:
            c = R.move_xyz(X, Y, z, a3=A3, verbose=False)
        L = loads(c); jump = max(abs(L[k] - base[k]) for k in L)
        print(f"z={z}: at ({c['x']:.0f},{c['y']:.0f},{c['z']:.0f}) loads {L} jump {jump}")
        if jump > 90: return False
    return True
ok = descend([-10, -20, -30, -40]) and descend([-45, -50, -55, -60, -65, -70, -75], grasp=True)
R.snap("captures/p2_low.jpg")
if not ok:
    R.move_xyz(X, Y, 0, a3=A3, verbose=False); raise SystemExit("ABORT: contact during descent")
g = 1.9; held = False
while g < 3.1:
    g = round(g + 0.06, 3); grip(g); c = R.status(); lag = g - c["g"]
    print(f"grip {g:.2f} got {c['g']:.3f} lag {lag:+.3f} loadG {c['tG']}")
    if lag > 0.10 or abs(c["tG"]) > 200: held = True; break
grip(round(c["g"] + 0.05, 3))      # hold just past contact, not the stalled command
R.snap("captures/p2_closed.jpg")
with R.grasp_mode(): c = R.move_xyz(X, Y, -45, a3=A3, verbose=False)
time.sleep(1.0); R.snap("captures/p2_lifted.jpg"); c2 = R.status()
print("lifted: z", round(c2["z"]), "g", round(c2["g"], 3), "loadG", c2["tG"])
with R.grasp_mode(): R.move_xyz(X, Y, -74, a3=A3, verbose=False)
grip(1.9); time.sleep(0.5)
R.move_xyz(X, Y, 0, a3=A3, verbose=False); R.snap("captures/p2_after.jpg"); print("done")
