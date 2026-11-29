"""Beat-synchronised joint-space choreography for the RoArm-M3 ("dance").

A move is a list of keyframes (beat_offset, {joint: delta_or_{"abs": v}}, ease) relative to a STAGE pose;
joints b s e t r g (rad). Moves start/end at the stage pose, so they chain. A choreography is a sequence of
moves at a tempo (BPM); it is interpolated at FRAME_HZ with smooth easing into a timed frame list, and EVERY
frame is validated (dance joint box, roarm.check_pose incl. sag, per-joint-send intermediates for every
skip-ahead stride the executor may use, roll/gripper range, tip clearance, joint velocity caps) before the
first byte is sent. Too fast -> the tempo is scaled down automatically (or refused below MIN_BPM).

    python dance.py --dry-run happy                 # plan + validate only, no I/O
    python dance.py --dry-run spec.json --plot out.png
    python dance.py --sim '{"bpm":100,"moves":[{"move":"nod","beats":4}]}'   # real executor vs fake serial
    python.exe dance.py --real happy                # Windows Python, moves the arm

Importing this module performs no robot I/O.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import kin
import roarm as _real_roarm

R = _real_roarm
J = "bsetrg"
FRAME_HZ = 20.0
DT = 1.0 / FRAME_HZ
STAGE = {"b": 0.0, "s": 0.05, "e": 1.95, "t": 0.4, "r": 0.0, "g": 3.1}   # tip ≈ (279, 0, 39) mm, ~156 mm above table — inside the low-aimed cameras' view
# Dance box (tighter than roarm.JOINT_RANGE / ROLL_RANGE) and gripper range.
DANCE_RANGE = {"b": (-1.2, 1.2), "s": (-0.4, 0.3), "e": (1.3, 2.2), "t": (-0.8, 1.2), "r": (-2.6, 2.6),
               "g": (1.55, 3.14)}
VEL_CAP = {"b": 1.5, "s": 1.0, "e": 1.0, "t": 2.5, "r": 2.5, "g": 2.5}      # rad/s
MIN_CLEAR_MM = 60.0       # tip above table
TABLE_FALLBACK_Z = -117.0
MIN_BPM, MAX_BPM = 40.0, 180.0
MAX_SECONDS = 120.0
SKIP_MAX = 6              # executor may skip at most this many frames per send (pre-validated strides 1..SKIP_MAX)
HEALTH_EVERY = 0.5        # s


# ------------------------------------------------------------------ easing
def _ease(name, u):
    u = min(1.0, max(0.0, u))
    if name == "linear":
        return u
    if name == "minjerk":
        return u * u * u * (10 - 15 * u + 6 * u * u)
    if name == "snap":            # robot-pop: min-jerk over the first half, then hold
        return _ease("minjerk", u / 0.5)
    return 0.5 - 0.5 * math.cos(math.pi * u)      # "cos" (default)


def K(beat, ease="cos", **deltas):
    return (float(beat), deltas, ease)


# ------------------------------------------------------------------ move library (amp 0..1, beats >= 1)
def mv_bow(a, n):
    """Deep courteous bow: lean forward, head down, hold, rise."""
    h = n / 2
    return [K(h * 0.8, "minjerk", s=0.3 * a, e=0.15 * a, t=0.7 * a), K(h * 1.2, "linear", s=0.3 * a, e=0.15 * a, t=0.7 * a),
            K(n, "minjerk")]


def mv_sway(a, n):
    """Lazy base sway L/R (one side per 2 beats), wrist counter-tilting and rolling like a head."""
    out, side = [], 1
    for k in range(2, int(n), 2):
        out.append(K(k, b=0.55 * a * side, t=-0.15 * a * side, r=0.35 * a * side)); side = -side
    return out + [K(n)]


def mv_nod(a, n):
    """Head-bang nod: wrist down on the off-beat, up on the beat."""
    out = []
    for k in range(int(n)):
        out += [K(k + 0.5, t=0.4 * a, s=0.04 * a), K(k + 1, t=-0.1 * a)]
    return out + [K(n)]


def mv_spin(a, n):
    """Wrist roll pirouette: +A, sweep to -A (~270 deg at amp 1), back to centre; head lifts while spinning."""
    A = 2.2 * a
    return [K(n * 0.25, r=A, t=-0.2 * a), K(n * 0.75, r=-A, t=-0.2 * a), K(n, "minjerk")]


def mv_clap(a, n):
    """Gripper 'claps' shut on every beat, with a small body bounce."""
    out = []
    for k in range(int(n)):
        out += [K(k + 0.5, g=-0.45 * a, s=-0.04 * a, t=-0.1 * a), K(k + 1, "linear", g=0.0)]
    return out + [K(n)]


def mv_wave(a, n):
    """Raise the arm high and wiggle the wrist roll like a waving hand."""
    up = dict(s=-0.2 * a, e=-0.3 * a, t=-0.2 * a)
    out, side, k = [K(1.5, "minjerk", **up)], 1, 2
    while k <= n - 2:
        out.append(K(k, **up, r=0.38 * a * side)); side, k = -side, k + 1
    return out + [K(n - 1.5, **up), K(n, "minjerk")]


def mv_look_around(a, n):
    """Curious scan: look left-up, hold, look right-down, hold, back to centre."""
    q = n / 4
    L = dict(b=0.8 * a, t=-0.35 * a, r=0.3 * a)
    Rr = dict(b=-0.8 * a, t=0.35 * a, r=-0.3 * a)
    return [K(q * 0.8, "minjerk", **L), K(q * 1.3, "linear", **L), K(q * 2.6, "minjerk", **Rr), K(q * 3.2, "linear", **Rr),
            K(n, "minjerk")]


def mv_robot_pop(a, n):
    """Staccato robot: snap to a pose on each beat and freeze."""
    poses = [dict(b=0.25 * a), dict(b=0.25 * a, t=0.35 * a), dict(t=0.35 * a, r=0.3 * a),
             dict(b=-0.25 * a, s=-0.1 * a, e=-0.15 * a, r=0.3 * a), dict(b=-0.25 * a, s=-0.1 * a, e=-0.15 * a, t=-0.3 * a),
             dict(t=-0.3 * a, r=-0.3 * a), dict(b=0.2 * a, r=-0.3 * a, g=-0.35 * a), dict(b=0.2 * a)]
    return [K(k + 1, "snap", **poses[k % len(poses)]) for k in range(int(n) - 1)] + [K(n, "snap")]


def mv_shimmy(a, n):
    """Fast small base/roll alternation every half beat."""
    out, side = [], 1
    for k in range(1, int(2 * n)):
        out.append(K(k / 2, b=0.12 * a * side, r=-0.22 * a * side, t=0.08 * a * side)); side = -side
    return out + [K(n)]


def mv_finale(a, n):
    """Big rise with arms-up claps (base swinging), then a sweeping descent to the stage pose."""
    up = dict(s=-0.22 * a, e=-0.35 * a, t=-0.25 * a)
    out = [K(1.5, "minjerk", **up)]
    k = 2
    while k + 1 <= n - 2:
        out += [K(k + 0.5, **up, g=-0.38 * a, b=0.15 * a * (1 if k % 2 else -1)), K(k + 1, "linear", **up)]
        k += 1
    return out + [K(n, "minjerk")]


def mv_bounce(a, n):
    """Groove bounce: shoulder/elbow dip on every beat."""
    out = []
    for k in range(int(n)):
        out += [K(k + 0.5, s=0.08 * a, e=0.1 * a, t=0.15 * a), K(k + 1)]
    return out + [K(n)]


MOVES = {"bow": mv_bow, "sway": mv_sway, "nod": mv_nod, "spin": mv_spin, "clap": mv_clap, "wave": mv_wave,
         "look_around": mv_look_around, "robot_pop": mv_robot_pop, "shimmy": mv_shimmy, "finale": mv_finale,
         "bounce": mv_bounce}
MIN_BEATS = {"spin": 4, "wave": 4, "look_around": 4, "finale": 4, "bow": 2, "sway": 2}

PRESETS = {
    "happy": {"bpm": 100, "moves": [{"move": "sway", "beats": 4, "amp": 0.7}, {"move": "nod", "beats": 4, "amp": 0.7},
                                    {"move": "clap", "beats": 4, "amp": 0.9}, {"move": "wave", "beats": 6, "amp": 0.8},
                                    {"move": "shimmy", "beats": 4, "amp": 0.8}, {"move": "bow", "beats": 4, "amp": 0.8}]},
    "robot": {"bpm": 90, "moves": [{"move": "robot_pop", "beats": 8, "amp": 1.0}, {"move": "look_around", "beats": 8, "amp": 0.8},
                                   {"move": "spin", "beats": 8, "amp": 0.8}, {"move": "robot_pop", "beats": 4, "amp": 0.8},
                                   {"move": "bow", "beats": 4, "amp": 0.6}]},
    "chill": {"bpm": 72, "moves": [{"move": "sway", "beats": 8, "amp": 0.8}, {"move": "look_around", "beats": 8, "amp": 0.6},
                                   {"move": "nod", "beats": 4, "amp": 0.5}, {"move": "spin", "beats": 8, "amp": 0.5},
                                   {"move": "bounce", "beats": 4, "amp": 0.6}, {"move": "bow", "beats": 4, "amp": 0.7}]},
    "celebrate": {"bpm": 120, "moves": [{"move": "wave", "beats": 6, "amp": 1.0}, {"move": "clap", "beats": 4, "amp": 0.8},
                                        {"move": "shimmy", "beats": 4, "amp": 0.85}, {"move": "spin", "beats": 8, "amp": 0.6},
                                        {"move": "bounce", "beats": 4, "amp": 0.8}, {"move": "finale", "beats": 8, "amp": 1.0}]},
}


# ------------------------------------------------------------------ composition -> keyframes -> frames
def _parse_spec(spec):
    if isinstance(spec, str):
        s = spec.strip()
        if s in PRESETS:
            spec = PRESETS[s]
        elif s.startswith("{"):
            spec = json.loads(s)
        elif os.path.exists(s):
            spec = json.load(open(s))
        else:
            raise ValueError(f"unknown preset {s!r}; presets: {sorted(PRESETS)}")
    if not isinstance(spec, dict) or not spec.get("moves"):
        raise ValueError('spec must be {"bpm": N, "moves": [{"move": name, "beats": n, "amp": 0..1}, ...]}')
    bpm = float(spec.get("bpm", 100))
    if not MIN_BPM <= bpm <= MAX_BPM:
        raise ValueError(f"bpm must be in [{MIN_BPM}, {MAX_BPM}]")
    stage = dict(STAGE)
    stage.update({k: float(v) for k, v in (spec.get("stage") or {}).items() if k in J})
    return bpm, stage, spec["moves"]


def compose(spec):
    """spec (dict | JSON string | preset name | path) -> (bpm, stage, absolute keyframes [(beat, {j: v}, ease)]).
    A move entry may also be {"move": "custom", "beats": n, "keys": [[beat, {"b": 0.2, "g": {"abs": 2.5}}, "cos"], ...]}."""
    bpm, stage, moves = _parse_spec(spec)
    keys, t0, names = [(0.0, dict(stage), "cos")], 0.0, []
    for i, m in enumerate(moves):
        name = m.get("move")
        beats = float(m.get("beats", 4))
        amp = float(m.get("amp", 0.7))
        if not 0.0 <= amp <= 1.0 or not 1 <= beats <= 32:
            raise ValueError(f"move {i}: amp must be 0..1 and beats 1..32")
        if name == "custom":
            raw = [(float(k[0]), k[1], k[2] if len(k) > 2 else "cos") for k in m.get("keys", [])]
            raw = sorted(raw, key=lambda k: k[0]) + [(beats, {}, "minjerk")]
        elif name in MOVES:
            beats = max(beats, MIN_BEATS.get(name, 1))
            raw = MOVES[name](amp, beats)
        else:
            raise ValueError(f"move {i}: unknown move {name!r}; moves: {sorted(MOVES)} or 'custom'")
        prev = 0.0
        for beat, d, ease in raw:
            if beat == prev and prev > 0:
                continue                                  # duplicate closing keyframe
            if not prev < beat <= beats:
                raise ValueError(f"move {i} ({name}): keyframe beat {beat} not increasing within (0, {beats}]")
            prev = beat
            pose = dict(stage)
            d = dict(d)
            if "xyz" in d:                                   # ENDPOINT keyframe: Cartesian target solved by IK
                import kin
                x, y, z = (float(v) for v in d.pop("xyz"))
                a3 = float(d.pop("tilt", 1.75))
                try:
                    qb, qs, qe, qt = kin.ik(x, y, z, a3)
                except ValueError as exc:
                    raise ValueError(f"move {i}: endpoint {x, y, z} unreachable ({exc})")
                pose.update({"b": qb, "s": qs, "e": qe, "t": qt})
            for j, v in d.items():
                if j not in J:
                    raise ValueError(f"move {i}: unknown joint {j!r}")
                pose[j] = float(v["abs"]) if isinstance(v, dict) else stage[j] + float(v)
            keys.append((t0 + beat, pose, ease))
        t0 += beats; names.append((name, beats))
    if any(abs(keys[-1][1][j] - stage[j]) > 1e-9 for j in J):
        keys.append((t0 + 1, dict(stage), "minjerk"))        # always finish on the stage pose
    return bpm, stage, keys, names


def frames_from_keys(keys, bpm):
    """Interpolate keyframes at FRAME_HZ -> [(t_seconds, {j: v})]."""
    spb = 60.0 / bpm
    total = keys[-1][0] * spb
    out, ki = [], 1
    for n in range(int(math.ceil(total / DT)) + 1):
        t = min(n * DT, total)
        beat = t / spb
        while ki < len(keys) - 1 and beat > keys[ki][0]:
            ki += 1
        (b0, p0, _), (b1, p1, ease) = keys[ki - 1], keys[ki]
        u = _ease(ease, (beat - b0) / (b1 - b0) if b1 > b0 else 1.0)
        out.append((round(t, 4), {j: p0[j] + (p1[j] - p0[j]) * u for j in J}))
    return out


# ------------------------------------------------------------------ validation
def _clearance(q4):
    x, y, z = kin.fk(*q4)
    tz = R.table_z(x, y)
    return z - (TABLE_FALLBACK_Z if tz is None else tz), (x, y, z)


def _order_ok(prev, q):
    """Mirror of roarm._send_joints: is there a per-joint send order whose partial poses are all safe?"""
    import itertools
    for perm in [(0, 1, 2, 3), (3, 2, 1, 0), (0, 3, 1, 2), (0, 3, 2, 1), (3, 0, 1, 2)] + list(itertools.permutations(range(4))):
        cur, seq = list(prev), []
        for i in perm:
            cur[i] = q[i]; seq.append(list(cur))
        if R._partial_ok(seq):
            return True
    return False


def validate(frames):
    """Raise SafetyError naming the first refused frame; else return stats (velocities, clearance)."""
    qs = [[f[1][j] for j in J] for f in frames]
    min_clear, min_rad, max_x = 1e9, 1e9, -1e9
    for i, ((t, p), q) in enumerate(zip(frames, qs)):
        try:
            for j in J:
                lo, hi = DANCE_RANGE[j]
                if not lo - 1e-9 <= p[j] <= hi + 1e-9:
                    raise R.SafetyError(f"{j}={p[j]:.3f} outside dance range [{lo}, {hi}]")
            R.check_pose(q[:4])
            R.check_roll(p["r"])
            c, (x, y, z) = _clearance(q[:4])
            if c < MIN_CLEAR_MM:
                raise R.SafetyError(f"tip {c:.0f} mm above table < {MIN_CLEAR_MM:.0f}")
            min_clear, min_rad, max_x = min(min_clear, c), min(min_rad, math.hypot(x, y)), max(max_x, x)
            for stride in range(1, SKIP_MAX + 1):
                if i >= stride and not _order_ok(qs[i - stride][:4], q[:4]):
                    raise R.SafetyError(f"no safe per-joint send order from frame {i - stride} (skip-ahead {stride})")
        except R.SafetyError as exc:
            raise R.SafetyError(f"frame {i} t={t:.2f}s {({j: round(p[j], 3) for j in J})}: {exc}") from exc
    vmax = {j: 0.0 for j in J}
    for (t0, a), (t1, b) in zip(frames, frames[1:]):
        if t1 > t0:
            for j in J:
                vmax[j] = max(vmax[j], abs(b[j] - a[j]) / (t1 - t0))
    return {"vmax": vmax, "min_clear_mm": min_clear, "min_radius_mm": min_rad, "max_x_mm": max_x}


# Measured step response (2026-11-29, T:101 acc 60): settling time ≈ T0 + K_PER_RAD·|Δ| per joint.
STEP_T0, STEP_K = 0.25, 0.9


def fit_keys_to_dynamics(keys, bpm, lead=0.15):
    """Endpoint mode: make every keyframe REACHABLE in its beat window. Each segment's joint change is scaled
    down (from the previous, already-fitted pose) until settle_time(|Δ|) fits the available time. Keeps the
    tempo (music sync); returns new keys and the average amplitude kept."""
    spb = 60.0 / bpm
    out, kept = [keys[0]], []
    prev = dict(keys[0][1])
    for (b0, _p0, _e0), (b1, p1, e1) in zip(keys, keys[1:]):
        avail = (b1 - b0) * spb * (1 + lead)
        dmax = max(abs(p1[j] - prev[j]) for j in J if j != "g")
        allowed = max(0.0, (avail - STEP_T0) / STEP_K)
        f = 1.0 if dmax <= allowed or dmax < 1e-6 else allowed / dmax
        new = {j: prev[j] + (p1[j] - prev[j]) * (1.0 if j == "g" else f) for j in J}
        out.append((b1, new, e1)); kept.append(f); prev = new
    return out, (sum(kept) / len(kept) if kept else 1.0)


def plan(spec):
    """Compose, interpolate, auto-scale tempo to the velocity caps, and validate every frame. Raises on refusal."""
    bpm, stage, keys, names = compose(spec)
    keys, amp_kept = fit_keys_to_dynamics(keys, bpm)
    R.check_pose([stage[j] for j in "bset"])
    eff = bpm
    for _ in range(8):
        frames = frames_from_keys(keys, eff)
        vmax = {j: 0.0 for j in J}
        for (t0, a), (t1, b) in zip(frames, frames[1:]):
            for j in J:
                vmax[j] = max(vmax[j], abs(b[j] - a[j]) / max(t1 - t0, 1e-6))
        ratio = max(vmax[j] / VEL_CAP[j] for j in J)
        if ratio <= 1.0:
            break
        eff = math.floor(eff / ratio * 0.98 * 2) / 2      # velocities scale ~linearly with tempo
        if eff < MIN_BPM:
            worst = max(J, key=lambda j: vmax[j] / VEL_CAP[j])
            raise R.SafetyError(f"needs tempo < {MIN_BPM} bpm to respect the {worst} velocity cap {VEL_CAP[worst]} rad/s")
    else:
        raise R.SafetyError("tempo scaling did not converge")
    if frames[-1][0] > MAX_SECONDS:
        raise R.SafetyError(f"dance lasts {frames[-1][0]:.0f} s > {MAX_SECONDS:.0f} s")
    stats = validate(frames)
    return {"bpm": bpm, "effective_bpm": eff, "stage": stage, "moves": names, "frames": frames, "keys": keys, "amplitude_kept": round(amp_kept, 2),
            "duration_s": frames[-1][0], **stats}


def summary(p):
    return {"frames": len(p["frames"]), "duration_s": round(p["duration_s"], 2), "bpm": p["bpm"],
            "effective_bpm": p["effective_bpm"], "moves": [f"{n}x{b:g}" for n, b in p["moves"]],
            "max_vel_rad_s": {j: round(v, 2) for j, v in p["vmax"].items()},
            "min_tip_clearance_mm": round(p["min_clear_mm"], 1), "min_radius_mm": round(p["min_radius_mm"], 1),
            "max_x_mm": round(p["max_x_mm"], 1), "amplitude_kept": p.get("amplitude_kept")}


# ------------------------------------------------------------------ executor (ONE serial session)
MEASURE = True
KEY_ACC = 60          # endpoint mode: strong acceleration so each beat's target is actually reached (acc 10 reached <50%)


def _cmd(s, joint, rad, acc=10):
    s.write((json.dumps({"T": 101, "joint": R.JOINT_ID[joint], "rad": round(float(rad), 4), "spd": 0, "acc": int(acc)},
                        separators=(",", ":")) + "\n").encode())


def execute_keyframes(p, log=print):
    """ENDPOINT mode (default): send only each keyframe's target pose at its beat time with a strong acceleration
    and let the servos move there themselves. The path between keyframes was already validated (the 20 Hz frames
    are the joint-space interpolation between the same endpoints)."""
    keys, stage, bpm = p["keys"], p["stage"], p["effective_bpm"]
    spb = 60.0 / bpm
    q_stage = [stage[j] for j in "bset"]
    s = R.open_serial(); sent = 0
    try:
        R.move_joints(q_stage, s=s, verbose=False)
        R.check_roll(stage["r"]); _cmd(s, "r", stage["r"]); time.sleep(0.03); _cmd(s, "g", stage["g"]); time.sleep(0.6)
        t0 = time.monotonic(); next_health = t0 + HEALTH_EVERY
        track, prev_pose = [], stage
        for beat, pose, _ease_name in keys[1:]:
            due = t0 + beat * spb - spb * 0.15               # send slightly early: servos need time to accelerate
            if MEASURE and due - time.monotonic() > 0.12:     # how far did we get toward the previous target?
                time.sleep(max(0.0, due - time.monotonic() - 0.11))   # sample just BEFORE the next send
                q = R._query(s, tries=1, window=0.1)
                if q: track.append({j: (round(prev_pose[j] - stage[j], 3), round(q[j] - stage[j], 3)) for j in "bsetr"})
            wait = due - time.monotonic()
            if wait > 0: time.sleep(wait)
            prev_pose = pose
            R._send_joints(s, [pose[j] for j in "bset"], acc=KEY_ACC)
            R.check_roll(pose["r"]); _cmd(s, "r", pose["r"], KEY_ACC); _cmd(s, "g", pose["g"], KEY_ACC)
            sent += 1
            if time.monotonic() >= next_health:
                st = R._query(s, tries=1, window=0.2)
                if st is not None: R.check_health(st)
                next_health = time.monotonic() + HEALTH_EVERY
        time.sleep(spb)
        end = R.move_joints(q_stage, s=s, verbose=False)
        reach = {}
        for j in "bsetr":
            cmd = [abs(c) for c, m in (t[j] for t in track) if abs(c) > 0.05]
            got = [abs(m) for c, m in (t[j] for t in track) if abs(c) > 0.05]
            if cmd: reach[j] = round(sum(got) / max(sum(cmd), 1e-9), 2)
        return {"ok": True, "mode": "keyframes", "keyframes_sent": sent, "reach_ratio": reach, "elapsed_s": round(time.monotonic() - t0, 2),
                "v": end["v"] / 100 if end else None}
    except (R.SafetyError, KeyboardInterrupt) as exc:
        st = R._query(s, tries=3)
        if st is not None: R.hold_here(s, st)
        log(f"ABORT at keyframe {sent}: {exc} -> holding current pose")
        return {"ok": False, "phase": "execution", "error": str(exc), "keyframes_sent": sent}
    finally:
        s.close()


def execute(p, log=print):
    """Run a validated plan: move_joints to stage, stream frames on time (skip-ahead when late, at most SKIP_MAX),
    health check every HEALTH_EVERY s; any SafetyError/health failure -> hold the measured pose and stop."""
    frames, stage = p["frames"], p["stage"]
    q_stage = [stage[j] for j in "bset"]
    s = R.open_serial()
    sent = skipped = 0
    try:
        R.move_joints(q_stage, s=s, verbose=False)            # seeds _LAST_CMD, ends exactly at stage
        R.check_roll(stage["r"])
        _cmd(s, "r", stage["r"]); time.sleep(0.03); _cmd(s, "g", stage["g"]); time.sleep(0.6)
        last_rg = {"r": stage["r"], "g": stage["g"]}
        t0 = time.monotonic(); next_health = t0 + HEALTH_EVERY; i = 0; misses = 0
        while i < len(frames) - 1:
            now = time.monotonic()
            due = int((now - t0) / DT)
            if due > i + SKIP_MAX:                            # too late: slip the timeline instead of jumping
                t0 += (due - i - SKIP_MAX) * DT; due = i + SKIP_MAX
            target = min(max(due, i + 1), len(frames) - 1)
            skipped += target - i - 1
            i = target
            f = frames[i][1]
            R._send_joints(s, [f[j] for j in "bset"])         # re-checks every intermediate; raises if unsafe
            for j in "rg":
                if abs(f[j] - last_rg[j]) > 0.004:
                    if j == "r":
                        R.check_roll(f[j])
                    _cmd(s, j, f[j]); last_rg[j] = f[j]; time.sleep(0.01)
            sent += 1
            if time.monotonic() >= next_health:
                st = R._query(s, tries=1, window=0.3)
                misses = 0 if st is not None else misses + 1
                if st is not None:
                    R.check_health(st)
                elif misses >= 3:
                    raise R.SafetyError("no feedback for 3 health checks")
                next_health = time.monotonic() + HEALTH_EVERY
            wait = t0 + (i + 1) * DT - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        end = R.move_joints(q_stage, s=s, verbose=False)      # settle back on stage (closed by construction)
        return {"ok": True, "sent": sent, "skipped": skipped, "elapsed_s": round(time.monotonic() - t0, 2),
                "v": end["v"] / 100 if end else None}
    except (R.SafetyError, KeyboardInterrupt) as exc:
        st = R._query(s, tries=3)
        if st is not None:
            R.hold_here(s, st)
        log(f"ABORT at frame {sent}: {exc} -> holding current pose")
        return {"ok": False, "phase": "execution", "error": str(exc), "sent": sent, "skipped": skipped}
    finally:
        s.close()


# ------------------------------------------------------------------ fake serial for --sim (no ports opened)
class _FakeSerial:
    """Accepts T:101 / T:105 lines, answers T:1051 feedback from the last commanded joints (instant servos)."""

    def __init__(self):
        import motions
        self.st = dict(motions._DryRoarm().status())          # motions' mock backend: home pose, r=0, g=3.13
        self.buf, self.writes = b"", 0

    def write(self, data):
        for line in data.decode().splitlines():
            c = json.loads(line); self.writes += 1
            if c.get("T") == 101:
                self.st["bsetrg"[c["joint"] - 1]] = c["rad"]
            elif c.get("T") == 105:
                x, y, z = kin.fk(*(self.st[k] for k in "bset"))
                fb = {"T": 1051, **{k: self.st[k] for k in "bsetrg"}, "x": x, "y": y, "z": z, "v": 1210,
                      **{"t" + k: 50 for k in "BSETRG"}, **{"torswitch" + k: 1 for k in "BSETRG"}}
                self.buf += (json.dumps(fb, separators=(",", ":")) + "\n").encode()

    def read(self, n):
        out, self.buf = self.buf[:n], self.buf[n:]
        if not out:
            time.sleep(0.002)
        return out

    def reset_input_buffer(self):
        self.buf = b""

    def close(self):
        pass


def _safe(fn):
    def wrapped(*a, **kw):
        try:
            return fn(*a, **kw)
        except (R.SafetyError, ValueError, TypeError, KeyError) as exc:
            return {"ok": False, "phase": "validation", "error": f"{type(exc).__name__}: {exc}"}
    wrapped.__name__, wrapped.__doc__ = fn.__name__, fn.__doc__
    return wrapped


@_safe
def dance(spec="happy", dry_run=False):
    """Perform a choreography: a preset name or {"bpm":N,"moves":[{"move":..,"beats":n,"amp":0..1}]}.
    Every frame is safety-checked first; tempo is reduced automatically if a joint would move too fast."""
    p = plan(spec)
    out = {"ok": True, "dry_run": bool(dry_run), **summary(p)}
    if not dry_run:
        out.update(execute_keyframes(p))
    return out


DANCE_SCHEMA = {
    "type": "object", "additionalProperties": False, "required": ["spec"],
    "properties": {"spec": {"description": f"preset name ({', '.join(PRESETS)}) or a choreography object",
                            "anyOf": [{"type": "string", "enum": sorted(PRESETS)}, {
                                "type": "object", "required": ["moves"], "properties": {
                                    "bpm": {"type": "number", "minimum": MIN_BPM, "maximum": MAX_BPM, "default": 100},
                                    "moves": {"type": "array", "minItems": 1, "maxItems": 24, "items": {
                                        "type": "object", "required": ["move"], "properties": {
                                            "move": {"type": "string", "enum": sorted(MOVES) + ["custom"],
                                                     "description": "named move, or 'custom' with keys"},
                                            "keys": {"type": "array", "description":
                                                     "custom only: [[beat, {\"xyz\": [x,y,z] mm, \"tilt\": rad, \"g\": {\"abs\": 1.6-3.1}}], ...] - "
                                                     "ENDPOINT keyframes solved by IK (x 150-320 forward, y ±150 left, z 0-120 above-arm-base; "
                                                     "table is z≈-117). Or joint offsets {\"b\": rad, ...}.",
                                                     "items": {"type": "array"}},
                                            "beats": {"type": "number", "minimum": 1, "maximum": 32, "default": 4},
                                            "amp": {"type": "number", "minimum": 0, "maximum": 1, "default": 0.7}}}}}}]}},
}
ACTIONS = {"dance": (dance, DANCE_SCHEMA, "Dance a safety-validated choreography (preset, beat-timed move list, or "
                     "'custom' moves with Cartesian ENDPOINT keyframes the arm reaches by IK; amplitudes are fitted "
                     "to the servos' measured speed so every beat lands). "
                     "Moves: " + ", ".join(sorted(MOVES)) + ".")}


def _plot(p, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not available; --plot skipped"); return
    t = [f[0] for f in p["frames"]]
    fig, ax = plt.subplots(figsize=(12, 5))
    for j in J:
        ax.plot(t, [f[1][j] for f in p["frames"]], label=j)
    ax.set_xlabel("s"); ax.set_ylabel("rad"); ax.legend(ncol=6)
    ax.set_title(f"{' | '.join(n for n, _ in p['moves'])}  @ {p['effective_bpm']} bpm")
    fig.tight_layout(); fig.savefig(path, dpi=110); print(f"plot -> {path}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--dry-run", action="store_true", help="plan + validate, no I/O")
    g.add_argument("--sim", action="store_true", help="run the real executor against a fake serial port")
    g.add_argument("--real", action="store_true", help="MOVE THE ARM (Windows Python)")
    ap.add_argument("spec", nargs="*", help="preset name(s), JSON string, or spec.json (default: all presets)")
    ap.add_argument("--plot", help="save a joint-trajectory PNG (first spec)")
    a = ap.parse_args(argv)
    specs = a.spec or list(PRESETS)
    ok = True
    for i, sp in enumerate(specs):
        try:
            p = plan(sp)
        except (R.SafetyError, ValueError) as exc:
            print(json.dumps({"spec": sp[:60], "ok": False, "refused": str(exc)})); ok = False; continue
        print(json.dumps({"spec": sp[:60], "ok": True, **summary(p)}))
        if a.plot and i == 0:
            _plot(p, a.plot)
        if a.sim:
            R.open_serial = _FakeSerial                        # process-local; every other path is the real code
            print(json.dumps(execute(p)))
        elif a.real:
            if os.path.exists(R.TEACH_FLAG):
                sys.exit("teach mode active; refusing to move")
            print(json.dumps(execute(p)))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
