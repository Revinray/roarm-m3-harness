import json, time, roarm as R
X, Y, A3 = 255, -140, 3.0
log = []
def st(): return R.status()
def grip(g):
    R.send({"T": 101, "joint": 6, "rad": round(g, 3), "spd": 0, "acc": 10}, wait=0.6)
def loads(c): return {k: c["t" + k] for k in "SET"}
grip(1.9); time.sleep(0.5)
base = loads(st()); print("baseline loads", base)
contact = False
for z in [-60]:
    c = R.move_xyz(X, Y, z, a3=A3, verbose=False)
    L = loads(c); jump = max(abs(L[k] - base[k]) for k in L)
    print(f"z={z}: at ({c['x']:.0f},{c['y']:.0f},{c['z']:.0f}) loads {L} jump {jump}")
    log.append(("down", z, L))
    if jump > 90:
        print("CONTACT suspected — stopping descent"); contact = True; break
R.snap("captures/pick_low.jpg")
if contact:
    R.move_xyz(X, Y, 0, a3=A3, verbose=False); raise SystemExit("aborted: contact during descent")
# close gradually
g = 1.9; held = False
while g < 3.1:
    g = round(g + 0.08, 3); grip(g); c = st()
    lag = g - c["g"]
    print(f"grip cmd {g:.2f} got {c['g']:.3f} lag {lag:+.3f} loadG {c['tG']}")
    if lag > 0.10 or abs(c["tG"]) > 200:
        held = True; print("-> object felt; holding"); break
R.snap("captures/pick_closed.jpg")
if not held:
    print("gripper closed fully without feeling the box (missed?)")
c = R.move_xyz(X, Y, -40, a3=A3, verbose=False); print("lifted to", round(c["z"]), "loadG", c["tG"], "g", round(c["g"], 3))
time.sleep(1.5); R.snap("captures/pick_lifted.jpg")
c = R.move_xyz(X, Y, -59, a3=A3, verbose=False); print("set down at", round(c["z"]))
grip(1.9); time.sleep(0.5)
R.move_xyz(X, Y, 0, a3=A3, verbose=False); grip(3.1)
R.snap("captures/pick_after.jpg"); print("done")
