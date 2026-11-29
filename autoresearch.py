"""Level-2 self-healing pick loop ("auto-researcher"): observe -> propose grasp params -> pick -> classify -> update.

Idea (Samuel): watch every failed attempt, say *why* it failed, change the one parameter that explains it, retry.
Each trial is appended to logs/trials.jsonl (params, observations, outcome) = the dataset for a level-3 policy.

    python autoresearch.py --mock [--seed 6] [-n 8]                    # simulated object, no hardware
    python autoresearch.py --real --pose pick_spot -n 5                # Windows Python: MOVES THE ARM
Options: --target "teal mints box", --ref-image captures/skills/front_210852.jpg, --place drop_spot, --log PATH.

Params per trial (all relative to the taught pose):
    dx, dy   learned xy correction (mm) on top of the measured object shift
    dz       height offset (mm; negative = deeper grip)
    droll    wrist-roll delta (rad) - from the object's measured yaw when the observer gives one
    open_g   gripper opening command before descent (smaller g = wider; see roarm.GRIP_TABLE)
    squeeze  extra close past first contact (rad) -> skills.SQUEEZE_RAD
Outcomes and their update rule (one explainable rule each, bounded by LIMITS):
    success  holding and lift not contradicted by cameras            -> stop
    missed   object unmoved, jaws closed on air                       -> 5 mm deeper; at depth limit: xy search spiral
    pushed   object moved but not lifted                              -> open ~8 mm wider, bias 4 mm along the push
    slipped  gripped on close but lost on lift                        -> squeeze +0.08, 5 mm deeper
    blocked  safety refusal / contact on descent                      -> raise 5 mm, open wider
    toppled  object's shape changed (tipped) or vanished              -> stop: needs a human reset
"""
from __future__ import annotations

import argparse, copy, json, math, os, random, sys, time
from dataclasses import asdict, dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "logs", "trials.jsonl")
REF_IMAGE = os.path.join(HERE, "captures", "skills", "front_210852.jpg")      # teach-time frame used by measure_shift.sh
GRIP_TABLE = [(3.13, 0.0), (2.8, 27.0), (2.5, 47.0), (2.2, 59.0), (1.9, 76.0), (1.6, 90.0)]   # = roarm.GRIP_TABLE
MOVE_TOL_MM = 8.0          # object displacement above this between before/after = it was moved
ROLL_SIGN = -1.0           # roll delta = ROLL_SIGN * yaw change (verify on camera before trusting on hardware)
LIMITS = {"dxy": 25.0, "dz": (-15.0, 20.0), "droll": 0.35, "open_g": (1.7, 2.8), "squeeze": (0.05, 0.35)}
SEARCH = [(6, 0), (0, 6), (-6, 0), (0, -6), (6, 6), (-6, -6)]


def width_mm(g):
    t = GRIP_TABLE
    if g >= t[0][0]: return 0.0
    for (g1, w1), (g2, w2) in zip(t, t[1:]):
        if g2 <= g <= g1: return w1 + (w2 - w1) * (g1 - g) / (g1 - g2)
    return t[-1][1]


@dataclass
class Params:
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    droll: float = 0.0
    open_g: float = 2.45
    squeeze: float = 0.15

    def clamp(self):
        n = math.hypot(self.dx, self.dy)
        if n > LIMITS["dxy"]: self.dx, self.dy = self.dx * LIMITS["dxy"] / n, self.dy * LIMITS["dxy"] / n
        self.dz = min(max(self.dz, LIMITS["dz"][0]), LIMITS["dz"][1])
        self.droll = min(max(self.droll, -LIMITS["droll"]), LIMITS["droll"])
        self.open_g = min(max(self.open_g, LIMITS["open_g"][0]), LIMITS["open_g"][1])
        self.squeeze = min(max(self.squeeze, LIMITS["squeeze"][0]), LIMITS["squeeze"][1])
        return self


# ------------------------------------------------------------------ propose / classify / update (pure functions)
def propose(taught, params, obs):
    """Grasp command = taught pose + measured object shift + learned correction; roll follows measured yaw."""
    sx, sy = obs.get("shift_mm") or (0.0, 0.0)
    if obs.get("yaw_deg") is not None:
        params.droll = ROLL_SIGN * math.radians(obs["yaw_deg"])
    params.clamp()
    x, y, z = taught["xyz"]
    return {"xyz": [round(x + sx + params.dx, 1), round(y + sy + params.dy, 1), round(z + params.dz, 1)],
            "roll": round(taught["joints"][4] + params.droll, 4), "open_g": round(params.open_g, 3),
            "open_mm": round(width_mm(params.open_g)), "squeeze": round(params.squeeze, 3)}


def classify(result, before, after):
    """-> (outcome, reason). Order matters: a held, lifted object may look 'changed' to the cameras."""
    if not result.get("ok"):
        err = str(result.get("error", ""))
        if "not where it was taught" in err: return "scene_changed", "pre-check saw the object move; re-observe"
        if err.startswith("safety") or "contact" in err: return "blocked", err[:90]
        return "error", err[:90]
    holding, lifted = result.get("holding"), result.get("lift_confirmed")
    if after.get("upright") is False:
        return "toppled", "object shape changed (tipped over)"
    if holding and lifted is True:
        return "success", "holding, cameras confirm lift"
    if holding and lifted is None:
        return "no_lift_check", "jaws holding but no camera lift check (perception down / no scene_ref) - not placing"
    if after.get("ok") and before.get("visible") and after.get("visible") is False:
        return "toppled", "object vanished from view without being held"
    if after.get("upright") is False:
        return "toppled", "object shape changed (tipped over)"
    if result.get("contact"):
        return "blocked", "jaw hit the object top on descent (load spike)"
    if holding and lifted is False:
        return "slipped", "jaws stalled on the object but cameras say it stayed on the table"
    mv = _moved(before, after)
    if mv is not None and math.hypot(*mv) > MOVE_TOL_MM:
        return "pushed", f"object moved {math.hypot(*mv):.0f} mm but was not lifted"
    return "missed", "object unmoved, jaws closed on air"


def _moved(before, after):
    a, b = before.get("xy_mm"), after.get("xy_mm")
    return None if a is None or b is None else (b[0] - a[0], b[1] - a[1])


def update(p, outcome, before, after, state):
    """Return (new Params, rule text). One rule per failure class."""
    q = copy.copy(p)
    if outcome == "missed":
        if q.dz > LIMITS["dz"][0] + 1e-6:
            q.dz -= 5; rule = "closed on air -> 5 mm deeper"
        else:
            sx, sy = SEARCH[state["search_i"] % len(SEARCH)]; state["search_i"] += 1
            q.dx += sx; q.dy += sy; rule = f"at depth limit -> xy search step ({sx:+d},{sy:+d})"
    elif outcome == "pushed":
        mx, my = _moved(before, after); n = math.hypot(mx, my) or 1.0
        q.dx += 4 * mx / n; q.dy += 4 * my / n; q.open_g -= 0.1
        rule = f"pushed -> bias 4 mm along push ({mx / n:+.2f},{my / n:+.2f}), open ~8 mm wider"
    elif outcome == "slipped":
        q.squeeze += 0.08; q.dz -= 5; rule = "slipped -> squeeze +0.08, 5 mm deeper"
    elif outcome == "blocked":
        q.dz += 5; q.open_g -= 0.1; rule = "blocked/contact -> raise 5 mm, open wider"
    elif outcome in ("scene_changed", "error"):
        rule = "no param change; re-observe"
    else:
        rule = "stop"
    return q.clamp(), rule


# ------------------------------------------------------------------ mock world (no hardware)
class MockWorld:
    """Simulated box + arm. Truth the loop never sees: object pose, camera bias, true top height.
    Jaw gap is along +x at roll delta 0 (matches NOTES: roll -1.5 -> gap along x)."""
    W, D, H = 35.0, 20.0, 75.0                # box: width across the jaw gap, depth, height (standing)

    def __init__(self, taught, seed=0):
        self.rng = random.Random(seed)
        r = self.rng
        self.taught = taught
        tx, ty, tz = taught["xyz"]
        self.ref_xy = (tx, ty)                                     # object centre when the pose was taught
        self.obj = [tx + r.uniform(-15, 15), ty + r.uniform(-15, 15)]
        self.yaw = r.uniform(-15, 15)                              # deg vs taught
        self.top_z = tz + r.uniform(8, 16)                         # taught pose grips only 8-16 mm deep
        self.cam_bias = (r.uniform(-8, 8), r.uniform(-8, 8))       # systematic homography error
        self.upright, self.on_table = True, True

    def observe(self, _ctx=None):
        if not self.on_table: return {"ok": True, "visible": False, "xy_mm": None, "shift_mm": None}
        n = lambda s: self.rng.gauss(0, s)
        xy = [self.obj[0] + self.cam_bias[0] + n(1.5), self.obj[1] + self.cam_bias[1] + n(1.5)]
        return {"ok": True, "visible": True, "xy_mm": [round(v, 1) for v in xy],
                "shift_mm": [round(xy[0] - self.ref_xy[0], 1), round(xy[1] - self.ref_xy[1], 1)],
                "yaw_deg": round(self.yaw + n(2.0), 1), "upright": self.upright, "images": None}

    def execute(self, cmd, params):
        r = self.rng
        cx, cy, cz = cmd["xyz"]
        cx += r.gauss(0, 1.0); cy += r.gauss(0, 1.0)               # residual arm error after closed-loop correction
        th = math.degrees(cmd["roll_delta"] / ROLL_SIGN)           # jaw axis yaw (deg) implied by the roll delta
        u = (math.cos(math.radians(th)), math.sin(math.radians(th)))
        ex, ey = self.obj[0] - cx, self.obj[1] - cy
        e_g, e_p = ex * u[0] + ey * u[1], -ex * u[1] + ey * u[0]
        d = math.radians(self.yaw - th)
        w_eff = self.W * abs(math.cos(d)) + self.D * abs(math.sin(d))
        clear = (width_mm(params.open_g) - w_eff) / 2
        depth = self.top_z - cz
        base = {"ok": True, "holding": False, "g": 3.12, "lift_confirmed": False, "mock": True,
                "sim": {"e_gap": round(e_g, 1), "e_perp": round(e_p, 1), "clear": round(clear, 1), "depth": round(depth, 1)}}
        if abs(e_p) > self.D / 2 + 8 or depth < 3 or abs(e_g) > clear + w_eff:
            return base                                            # closed on air
        if abs(e_g) > clear - 1:                                   # a jaw lands on the box
            if depth > 18:
                return {**base, "contact": True}
            push = abs(e_g) - clear + 4
            s = 1 if e_g > 0 else -1
            self.obj[0] += s * push * u[0]; self.obj[1] += s * push * u[1]
            if push > 8 and depth > 10 and r.random() < 0.2: self.upright = False
            return base
        if depth < 10 or (depth < 20 and params.squeeze < 0.22):
            return {**base, "holding": True, "g": 2.75}          # stalls on the box, slides out on the lift
        self.on_table = False
        return {**base, "holding": True, "g": 2.71, "lift_confirmed": True}


# ------------------------------------------------------------------ real hooks (Windows Python, hardware)
class RealHooks:
    """observe = measure_shift.sh logic through the perception server (front-cam bbox bottom-centre -> table
    via the cam-4 homography, minus the same point in the teach-time frame); execute = skills.pick on a
    temporary pose (taught pose + params), removed afterwards."""
    TMP = "_autoresearch_trial"

    def __init__(self, pose, target, ref_image):
        import skills, scene                                    # imported only in --real mode
        self.skills, self.scene, self.pose, self.target = skills, scene, pose, target
        self.taught = skills._load()[pose]
        self.ref_scene = self.taught.get("scene_ref")
        self.ref = self._front(self.ref_scene) if self.ref_scene else scene.observe(ref_image, target, cam="front")
        self.last = None

    def _front(self, snap):
        return (snap or {}).get("per_object", {}).get(self.target, {}).get("front") or {"visible": False}

    def observe(self, _ctx=None):
        snap, note = self.skills._scene_now([self.target], "autoresearch")
        if snap is None: return {"ok": False, "visible": None, "note": note}
        self.last, f = snap, self._front(snap)
        out = {"ok": True, "visible": bool(f.get("visible")), "xy_mm": f.get("table_xy_mm"), "shift_mm": None,
               "yaw_deg": None, "img_angle_deg": f.get("angle_deg"), "images": snap.get("cameras"),
               "scene_saved": snap.get("saved")}
        if f.get("table_xy_mm") and self.ref.get("table_xy_mm"):
            out["shift_mm"] = [round(a - b, 1) for a, b in zip(f["table_xy_mm"], self.ref["table_xy_mm"])]
        if self.ref_scene:
            cmp = self.scene.compare(self.ref_scene, snap, tol_px=1e9, tol_deg=1e9, area_ratio=(0, 1e9))
            out["upright"] = not any("shape" in r for r in cmp["reasons"])
        elif f.get("aspect") and self.ref.get("aspect"):
            a, b = f["aspect"], self.ref["aspect"]; out["upright"] = max(a, b) / min(a, b) <= 1.4
        return out

    def execute(self, cmd, params):
        s = self.skills
        p = copy.deepcopy(self.taught); p.pop("scene_ref", None)
        p["xyz"] = cmd["xyz"]; p["joints"][4] = cmd["roll"]; p["joints"][5] = params.open_g + 0.15   # pick opens to g-0.15
        if self.last: p["scene_ref"] = self.last                # lift check vs the scene we just observed
        p["desc"] = f"autoresearch temp pose from {self.pose}"; p["internal"] = True
        d = s._load(); d[self.TMP] = p; s._save(d)
        old = s.SQUEEZE_RAD; s.SQUEEZE_RAD = params.squeeze
        try:
            res = s.pick(self.TMP)
        finally:
            s.SQUEEZE_RAD = old
            d = s._load(); d.pop(self.TMP, None); s._save(d)
        res.pop("trace", None)
        for k in ("scene_now", "scene_ref", "compare", "scene_compare"): res.pop(k, None)   # keep the log small
        return res


# ------------------------------------------------------------------ loop
def run(taught, observe, execute, n=6, log_path=LOG, meta=None, out=print):
    meta = dict(meta or {}); run_id = time.strftime("%Y%m%d-%H%M%S")
    p = Params(open_g=round(taught["joints"][5] - 0.15, 3)).clamp()
    state, rows, obs, final = {"search_i": 0}, [], observe({"trial": 0}), "exhausted"
    os.makedirs(os.path.dirname(log_path), exist_ok=True)
    out(f"{'#':>2} {'shift mm':>13} {'corr mm':>11} {'dz':>4} {'roll':>6} {'open':>5} {'sqz':>4}  {'outcome':<8} next-trial rule")
    for i in range(1, n + 1):
        if not obs.get("ok") or not obs.get("visible") or obs.get("shift_mm") is None:
            final = "no_observation"; out(f"   stop: cannot locate the object ({obs.get('note', 'not visible')})"); break
        cmd = propose(taught, p, obs); cmd["roll_delta"] = round(p.droll, 4)
        t0 = time.time(); res = execute(cmd, p); dur = round(time.time() - t0, 2)
        after = observe({"trial": i})
        outcome, reason = classify(res, obs, after)
        newp, rule = update(p, outcome, obs, after, state)
        rec = {"ts": time.strftime("%FT%T"), "run": run_id, **meta, "trial": i, "params": asdict(p), "command": cmd,
               "obs_before": obs, "result": res, "obs_after": after, "outcome": outcome, "reason": reason,
               "rule": rule, "dur_s": dur}
        with open(log_path, "a", encoding="utf-8") as f: f.write(json.dumps(rec, default=str) + "\n")
        s = obs["shift_mm"]
        out(f"{i:>2} {s[0]:+6.1f},{s[1]:+6.1f} {p.dx:+5.1f},{p.dy:+5.1f} {p.dz:+4.0f} {p.droll:+6.2f} "
            f"{cmd['open_mm']:>3}mm {p.squeeze:4.2f}  {outcome:<8} {rule}")
        rows.append(rec); p, obs = newp, after
        if outcome == "success": final = "success"; break
        if outcome == "toppled": final = "needs_human_reset"; break
        if outcome == "no_lift_check": final = "unverified_hold"; break
    out(f"result: {final} after {len(rows)} trial(s); logged to {log_path}")
    return {"final": final, "trials": rows, "params": asdict(p)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    m = ap.add_mutually_exclusive_group(required=True)
    m.add_argument("--mock", action="store_true", help="simulated object/arm, no hardware")
    m.add_argument("--real", action="store_true", help="drive the arm via skills.py (Windows Python)")
    ap.add_argument("--pose", default="pick_spot"); ap.add_argument("--target", default="teal mints box")
    ap.add_argument("-n", type=int, default=6); ap.add_argument("--seed", type=int, default=6)
    ap.add_argument("--ref-image", default=REF_IMAGE); ap.add_argument("--log", default=LOG)
    ap.add_argument("--place", help="(real) place the object at this pose after a success")
    a = ap.parse_args(argv)
    meta = {"mode": "mock" if a.mock else "real", "target": a.target, "pose": a.pose}
    if a.mock:
        taught = json.load(open(os.path.join(HERE, "poses.json"))).get(a.pose) if os.path.exists(os.path.join(HERE, "poses.json")) else None
        taught = taught or {"xyz": [260.1, -27.2, -97.1], "joints": [-0.1043, 0.5844, 1.8101, 0.6228, -1.5723, 2.5986]}
        w = MockWorld(taught, a.seed); meta["seed"] = a.seed
        print(f"[mock] true object offset {w.obj[0] - w.ref_xy[0]:+.1f},{w.obj[1] - w.ref_xy[1]:+.1f} mm, yaw {w.yaw:+.1f} deg, "
              f"camera bias {w.cam_bias[0]:+.1f},{w.cam_bias[1]:+.1f} mm, taught depth {w.top_z - taught['xyz'][2]:.0f} mm")
        r = run(taught, w.observe, w.execute, a.n, a.log, meta)
    else:
        sys.path.insert(0, HERE)
        h = RealHooks(a.pose, a.target, a.ref_image)
        r = run(h.taught, h.observe, h.execute, a.n, a.log, meta)
        if r["final"] == "success" and a.place:
            print(json.dumps(h.skills.place(a.place), default=str)[:300])
    return 0 if r["final"] == "success" else 1


if __name__ == "__main__":
    raise SystemExit(main())
