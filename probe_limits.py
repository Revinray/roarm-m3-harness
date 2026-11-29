"""Probe a joint's range from home in small steps (FK-checked vs LIMITS). Stops at no-progress or load rise."""
import json, sys, time, roarm as R, kin
IDX = {"b": 0, "s": 1, "e": 2, "t": 3}
def probe(s, joint, direction, step=0.03, max_steps=40):
    st = R._query(s); q = [st[k] for k in "bset"]; i = IDX[joint]; log = []
    for n in range(max_steps):
        q2 = list(q); q2[i] += direction * step
        try: R.check_target(*kin.fk(*q2))
        except R.SafetyError as e: log.append(("box", str(e))); break
        s.write((json.dumps({"T":101,"joint":R.JOINT_ID[joint],"rad":round(q2[i],4),"spd":0,"acc":10},separators=(",",":"))+"\n").encode())
        cur = R._settle(s, timeout=3); got = cur[joint]
        load = abs(cur["t" + joint.upper()])
        log.append((round(q2[i], 3), round(got, 3), load))
        if len(log) >= 4 and isinstance(log[-4][1], float) and abs(got - log[-4][1]) < 0.02:
            log.append(("stalled", f"cmd {q2[i]:.3f} got {got:.3f}, no progress over 3 steps")); break
        if load > 300: log.append(("load", load)); break
        q = q2
    return log
with R.open_serial() as s:
    home = [R._query(s)[k] for k in "bset"]
    import sys as _s
    plan = [tuple(a.split(":")) for a in _s.argv[1:]] or [("e", "-1")]
    for joint, d in ((j, int(dd)) for j, dd in plan):
        lg = probe(s, joint, d)
        print(f"{joint} {'+' if d>0 else '-'}:", lg[-4:])
        R._send_joints(s, home); R._settle(s)
