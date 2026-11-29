"""Learn to stack: pick a cube (feel-and-react grip), hold it above the base cube, LEARN how small moves show up in both cameras
(local image Jacobian, no calibration), correct, lower, release, verify with the cameras.  python stack_lab.py run TOP BASE [tries]"""
import os, sys, json, math, time
import numpy as np, cv2
os.environ["ROARM_NARRATE"] = "1"; os.environ["ROARM_ASK_HELP"] = "0"
import roarm as R, cubes, cubepick as CP, skills as S, camgrab
CAMS = {"front": 2, "back": 3}; GAP = 16.0; STEP = 7.0; GRIP_H = None
_P = cv2.aruco.DetectorParameters(); _P.adaptiveThreshWinSizeMin, _P.adaptiveThreshWinSizeMax, _P.adaptiveThreshWinSizeStep = 3, 45, 6
_P.minMarkerPerimeterRate = .01; _P.polygonalApproxAccuracyRate = .06; _P.errorCorrectionRate = .8; _P.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_D = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), _P); _CL = cv2.createCLAHE(3.0, (8, 8))
def tags_in(f, letter):
    """Tag corners of one cube: 2x zoom, raw + contrast-boosted + brightened (held cube: small, half hidden, dark background)."""
    g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)[:560]; g = cv2.resize(g, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC); out = {}
    for im in (g, _CL.apply(g), cv2.convertScaleAbs(g, alpha=1.8, beta=25)):
        cs, ids, _r = _D.detectMarkers(im)
        for cc, t in zip(cs, ids.ravel() if ids is not None else []):
            if int(t) // 6 == cubes.NAMES.index(letter) and int(t) < 18 and cv2.contourArea(cc) > 150: out[int(t)] = cc.reshape(4, 2) / 2
    return out
REF = {}
def px(letter, n=4, lock=None):
    """{cam: cube centre px}. Uses the mean of the tags' centres; `lock` keeps to one set of tags so the point does not jump."""
    out = {}
    for c, i in CAMS.items():
        P = {}
        for _ in range(n):
            for t, q in tags_in(camgrab.grab(i), letter).items(): P.setdefault(t, []).append(q.mean(0))
        P = {t: np.median(v, axis=0) for t, v in P.items() if len(v) >= 1}
        if P: out[c] = np.mean(list(P.values()), axis=0)
    return out
def vec(top, base):
    cs = [c for c in CAMS if c in top and c in base]; return cs, np.concatenate([top[c] - base[c] for c in cs]) if cs else None
def go(x, y, z):
    for a3 in (3.0, 2.85, 2.7):                                        # tilt rather than stop when the wrist limit is near (high + far)
        try: R.move_xyz(x, y, z, a3=a3, verbose=False, tol=1.2); break
        except R.SafetyError as e:
            if "outside range" not in str(e) or a3 == 2.7: raise
    time.sleep(.35); st = R.status(); R.check_health(st); return np.array([st["x"], st["y"], st["z"]])
def held(): st = R.status(); return 1.6 < st["g"] < 2.85
def find_view(letter, _p):
    """Sub-skill: turn the wrist until BOTH cameras see the held cube (most tag corners)."""
    best = None
    for roll in (-1.5, -1.1, -.7, -1.9, -2.3, -.3):
        R.check_roll(roll); R.send({"T": 101, "joint": 5, "rad": roll, "spd": 0, "acc": 10}, wait=.9)
        if not held(): break
        n = {}
        for c, i in CAMS.items():
            hits = 0
            for _ in range(4):
                cs, ids, _r = cubes._DET.detectMarkers(cv2.cvtColor(camgrab.grab(i), cv2.COLOR_BGR2GRAY))
                hits += ids is not None and any(int(t) // 6 == cubes.NAMES.index(letter) for t in ids.ravel())
            n[c] = hits
        sc = min(n.values()) * 10 + sum(n.values())
        if best is None or sc > best[0]: best = (sc, roll, n)
        if min(n.values()) == 4: break
    R.send({"T": 101, "joint": 5, "rad": best[1], "spd": 0, "acc": 10}, wait=1.0); return {"roll": best[1], "seen": best[2]}
OFF_FILE = "logs/held_offset.json"      # held cube centre - tip, (radial, tangential) mm: LEARNED from where cubes actually land
def load_off():
    try: return json.load(open(OFF_FILE))["off"]
    except Exception: return [0.5, -9.5]                     # from the two logged set-downs 17:28 / 17:29
def attempt(top, base):
    global GRIP_H
    if GRIP_H is not None and held(): out = {"lifted": True, "still_held": True}
    else:
        S._rise_if_low(); r = CP.pick_cube(top, ask_help=False); out = {"lifted": r.get("lifted")}
        if not r.get("lifted"): return out
        GRIP_H = r["feel"][-1]["contact_up_mm"]
    h = GRIP_H; loc = CP.find(base)
    if not loc.get("ok"): return {**out, "error": "base cube not seen"}
    B0 = np.array(loc["xy"]); off = load_off(); out["offset_used"] = [round(o, 1) for o in off]; x, y = CP._tip_for_centre(*B0, off); zt = lambda: R.table_z(x, y) + h + cubes.CUBE_MM
    base_px = px(base); fc = np.array(json.load(open("cameras_3d.json"))["front"]["C_mm"][:2]); los = B0 - fc; los /= np.linalg.norm(los); w = np.array([-los[1], los[0]])
    S.say("Holding it above the other cube. Lining up.")
    with R.grasp_mode():
        go(x, y, zt() + 60); p0 = go(x, y, zt() + GAP); v0 = px(top).get("front")
        if v0 is None or not held(): go(x, y, zt() + 60); return {**out, "error": "front camera cannot see the held cube"}
        p1 = go(x + 9 * w[0], y + 9 * w[1], zt() + GAP); v1 = px(top).get("front"); pu = go(x, y, zt() + GAP + 9); vu = px(top).get("front"); p0 = go(x, y, zt() + GAP); v0 = px(top).get("front")
        if v1 is None or vu is None or v0 is None: go(x, y, zt() + 60); return {**out, "error": "lost sight while learning"}
        gu = float((v1 - v0)[0] / max(1e-6, np.dot((p1 - p0)[:2], w))); up = (vu - v0) / max(1e-6, (pu - p0)[2]); out["px_per_mm_side"] = round(gu, 2); out["side_mm"] = []; aligned = False
        for k in range(4):
            v = px(top).get("front")
            if v is None: break
            e = float((base_px["front"] + up * (cubes.CUBE_MM + GAP) - v)[0] / gu) if abs(gu) > .5 else 99; out["side_mm"].append(round(e, 1))
            if abs(e) < 4: aligned = True; break
            if abs(e) > 45: break
            x, y = x + .9 * e * w[0], y + .9 * e * w[1]; go(x, y, zt() + GAP)
        if not aligned: go(x, y, zt() + 60); return {**out, "error": "not aligned: not releasing"}
        tip = go(x, y, zt() + 7); tip = go(x, y, zt() + 2.5); GRIP_H = None; S._open_to(R.g_for_width(52)); time.sleep(.6); go(x, y, zt() + 25); go(x, y, zt() + 85)
    R.move_joints([-.6, 0, 1.6, 0], verbose=False); time.sleep(.8)
    tv, bv = px(top), px(base); c = cubes.find_cubes()["cubes"]
    ups = []
    if "front" in tv and "front" in bv: d = tv["front"] - bv["front"]; out["front_rise_mm"] = round(float(d[1] / up[1]), 1); out["front_side_mm"] = round(float((d - up * cubes.CUBE_MM)[0] / gu), 1); ups.append(22 < out["front_rise_mm"] < 42 and abs(out["front_side_mm"]) < 18)
    out["stacked"] = bool(ups and all(ups)); out["base_moved_mm"] = round(float(np.linalg.norm(np.array(c[base]["xy_mm"]) - B0))) if base in c else None
    if not out["stacked"] and top in c:                                                                # learn from the miss: where did it really land vs the tip?
        land = np.array(c[top]["xy_mm"]); d = land - tip[:2]; b = math.atan2(tip[1], tip[0]); m = [d[0] * math.cos(b) + d[1] * math.sin(b), -d[0] * math.sin(b) + d[1] * math.cos(b)]; out["landed_offset"] = [round(v, 1) for v in m]
        if np.hypot(*m) < 70: new = [off[q] + .6 * (m[q] - off[q]) for q in (0, 1)]; json.dump({"off": new, "t": time.strftime("%T")}, open(OFF_FILE, "w")); out["offset_learned"] = [round(v, 1) for v in new]
    return out
if __name__ == "__main__":
    top, base, n = sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else 3
    st = R.status(); R.check_health(st); R.seed_last_cmd(st)
    if held() and st["tG"] < -100: GRIP_H = json.loads(open("logs/grip_feel.jsonl").read().strip().split("\n")[-1])["feel"][-1]["contact_up_mm"]; print("already holding, grip height", GRIP_H, flush=True)
    for i in range(n):
        S.say(f"Stacking, try {i + 1}.")
        try: o = attempt(top, base)
        except R.SafetyError as e: o = {"error": f"stopped: {e}"}
        print(json.dumps({"try": i + 1, **o}), flush=True); open("logs/stack_trials.jsonl", "a").write(json.dumps({"t": time.strftime("%F %T"), **o}) + "\n")
        if o.get("stacked"): S.say("Stacked! I did it.", volume=80); break
        S.say("Not stacked. Looking again.")
        if "stopped" in str(o.get("error")): break
    try: S.rest()
    except Exception as e: print("rest", e)
