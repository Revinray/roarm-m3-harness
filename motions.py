"""Smooth, parameterised RoArm-M3 motions.

Normal imports are inert: no serial port is opened until an action is called.
Run ``python motions.py --dry-run [ACTION]`` to plan without robot I/O.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import math
from typing import Iterable, Sequence

import kin
import roarm as _real_roarm


Pose = tuple[float, float, float, float]
STREAM_DT = 0.08  # s between streamed joint targets (~12 Hz)
SPACING_MM = 8.0  # cosine easing makes the largest sample gap about 12.6 mm
DOWN_A3 = math.pi
LOOK_A3 = 2.6  # steeply table-facing while retaining wrist-pitch margin at z=57
HOME_POSE: Pose = (350.0, 0.0, 200.0, 1.75)


class _DryRoarm:
    """I/O-free facade: safety math is real; movement only updates memory."""

    SafetyError = _real_roarm.SafetyError
    check_target = staticmethod(_real_roarm.check_target)
    check_joints = staticmethod(_real_roarm.check_joints)
    check_pose = staticmethod(_real_roarm.check_pose)
    table_z = staticmethod(_real_roarm.table_z)
    floor_z = staticmethod(_real_roarm.floor_z)
    grasp_mode = staticmethod(_real_roarm.grasp_mode)

    def __init__(self) -> None:
        q = kin.ik(*HOME_POSE)
        self._state = {**dict(zip("bset", q)), "r": 0.0, "g": 3.13}
        self._set_xyz(q)

    def _set_xyz(self, q: Sequence[float]) -> None:
        self._state.update(zip("bset", q))
        self._state.update(zip("xyz", kin.fk(*q)))

    def status(self) -> dict:
        return dict(self._state)

    def move_xyz(self, x, y, z, a3=None, **_kwargs) -> dict:
        if a3 is None:
            a3 = kin.tool_angle(*(self._state[k] for k in "set"))
        q = kin.ik(x, y, z, a3)
        self._set_xyz(q)
        return self.status()

    def move_joints(self, q, **_kwargs) -> dict:
        self._set_xyz(q)
        return self.status()

    def send(self, cmd, wait=0.0):
        if cmd.get("T") == 101 and cmd.get("joint") == 5:
            self._state["r"] = float(cmd["rad"])
        return []


R = _real_roarm
DRY_RUN = False


def set_dry_run(enabled: bool = True) -> None:
    """Select the I/O-free backend (intended for the CLI and tests)."""
    global R, DRY_RUN
    DRY_RUN = bool(enabled)
    R = _DryRoarm() if enabled else _real_roarm


def _pose(values: Sequence[float]) -> Pose:
    if len(values) != 4 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError("waypoints must be finite (x, y, z, a3) quadruples")
    return tuple(float(v) for v in values)  # type: ignore[return-value]


def smooth_path(waypoints: Iterable[Sequence[float]], spacing_mm: float = SPACING_MM) -> list[Pose]:
    """Cosine-ease Cartesian waypoint segments into closely spaced samples."""
    points = [_pose(p) for p in waypoints]
    if not points:
        raise ValueError("at least one waypoint is required")
    if not math.isfinite(spacing_mm) or spacing_mm <= 0:
        raise ValueError("spacing_mm must be positive")
    out = [points[0]]
    for p0, p1 in zip(points, points[1:]):
        distance = math.dist(p0[:3], p1[:3])
        angle_distance = abs(p1[3] - p0[3]) * 50.0
        steps = max(1, math.ceil(max(distance, angle_distance) / spacing_mm))
        for i in range(1, steps + 1):
            u = 0.5 - 0.5 * math.cos(math.pi * i / steps)
            out.append(tuple(a + (b - a) * u for a, b in zip(p0, p1)))
    return out


def _validate(samples: Sequence[Pose]) -> list[tuple[float, float, float, float]]:
    joints = []
    for i, (x, y, z, a3) in enumerate(samples):
        try:
            R.check_target(x, y, z)
            q = kin.ik(x, y, z, a3)
            R.check_pose(q)
        except (R.SafetyError, ValueError) as exc:
            raise R.SafetyError(f"sample {i}/{len(samples) - 1} ({x:.1f}, {y:.1f}, {z:.1f}, a3={a3:.3f}): {exc}") from exc
        joints.append(tuple(q))
    return joints


def _stats(samples: Sequence[Pose], joints: Sequence[Sequence[float]]) -> dict:
    reaches = [math.hypot(p[0], p[1]) for p in samples]
    ranges = {k: [round(min(q[i] for q in joints), 4), round(max(q[i] for q in joints), 4)]
              for i, k in enumerate("bset")}
    return {"samples": len(samples), "reach_mm": [round(min(reaches), 1), round(max(reaches), 1)],
            "joint_range_rad": ranges}


def run_waypoints(waypoints: Iterable[Sequence[float]], spacing_mm: float = SPACING_MM) -> dict:
    """Prevalidate a complete smooth Cartesian path, then execute it sample-by-sample."""
    samples = smooth_path(waypoints, spacing_mm)
    try:
        joints = _validate(samples)
    except R.SafetyError as exc:
        return {"ok": False, "phase": "validation", "error": str(exc), "samples": len(samples)}
    report = _stats(samples, joints)
    if DRY_RUN:
        return {"ok": True, "dry_run": True, **report}
    try:
        # first get to the path start precisely, then stream the rest smoothly over one serial session
        R.move_xyz(*samples[0][:3], a3=samples[0][3], verbose=False)
        R.stream_path([tuple(p) for p in samples[1:]] or [tuple(samples[0])], dt=STREAM_DT)
    except R.SafetyError as exc:
        return {"ok": False, "phase": "execution", "error": str(exc), **report}
    return {"ok": True, **report, "final_pose": list(samples[-1])}


def _safe_action(fn):
    def wrapped(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except (R.SafetyError, ValueError, TypeError) as exc:
            return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
    wrapped.__name__, wrapped.__doc__ = fn.__name__, fn.__doc__
    return wrapped


def _table(x: float, y: float) -> float:
    z = R.table_z(float(x), float(y))
    return -117.0 if z is None else float(z)


@_safe_action
def point_at(x: float, y: float, height: float = 60) -> dict:
    """Move above a table point with the tool pointing down."""
    return run_waypoints([HOME_POSE, (x, y, _table(x, y) + height, DOWN_A3)])


@_safe_action
def hover_over(x: float, y: float, height: float) -> dict:
    """Hover height millimetres above the taught table."""
    return run_waypoints([HOME_POSE, (x, y, _table(x, y) + height, DOWN_A3)])


@_safe_action
def nudge(x: float, y: float, dx: float, dy: float, height_above_table: float = 15) -> dict:
    """Approach behind an object, push by (dx,dy), then lift."""
    length = math.hypot(dx, dy)
    if length < 1.0:
        raise ValueError("nudge displacement must be at least 1 mm")
    ux, uy = dx / length, dy / length
    bx, by = x - 35.0 * ux, y - 35.0 * uy
    ex, ey = x + dx, y + dy
    clearance = max(50.0, height_above_table + 35.0)
    waypoints = [HOME_POSE, (bx, by, _table(bx, by) + clearance, DOWN_A3),
                 (bx, by, _table(bx, by) + height_above_table, DOWN_A3),
                 (ex, ey, _table(ex, ey) + height_above_table, DOWN_A3),
                 (ex, ey, _table(ex, ey) + clearance, DOWN_A3)]
    with R.grasp_mode():
        return run_waypoints(waypoints)


@_safe_action
def sweep(x0: float, y0: float, x1: float, y1: float, height_above_table: float) -> dict:
    """Lower at one end, sweep in a straight line, and lift."""
    clearance = max(50.0, height_above_table + 35.0)
    waypoints = [HOME_POSE, (x0, y0, _table(x0, y0) + clearance, DOWN_A3),
                 (x0, y0, _table(x0, y0) + height_above_table, DOWN_A3),
                 (x1, y1, _table(x1, y1) + height_above_table, DOWN_A3),
                 (x1, y1, _table(x1, y1) + clearance, DOWN_A3)]
    with R.grasp_mode():
        return run_waypoints(waypoints)


@_safe_action
def wave(times: int = 2, amplitude_rad: float = 0.3) -> dict:
    """Wiggle the base and wrist around a prevalidated home-ish pose."""
    times = int(times)
    if not 1 <= times <= 10 or not 0.0 < amplitude_rad <= 0.6:
        raise ValueError("times must be 1..10 and amplitude_rad must be in (0, 0.6]")
    q0 = kin.ik(*HOME_POSE)
    qs = [q0]
    for _ in range(times):
        qs.extend([(q0[0] - amplitude_rad, *q0[1:]), (q0[0] + amplitude_rad, *q0[1:])])
    qs.append(q0)
    for i, q in enumerate(qs):
        try:
            R.check_pose(q)
        except R.SafetyError as exc:
            raise R.SafetyError(f"wave pose {i}: {exc}") from exc
    poses = [(*kin.fk(*q), kin.tool_angle(*q[1:])) for q in qs]
    report = _stats(poses, qs)
    if not DRY_RUN:
        r0 = float(R.status()["r"]); R.check_roll(r0 - amplitude_rad); R.check_roll(r0 + amplitude_rad)
        rolls = [r0] + [r0 + amplitude_rad * (-1 if i % 2 == 0 else 1)
                        for i in range(2 * times)] + [r0]
        for i, q in enumerate(qs):
            try:
                R.move_joints(q, verbose=False, approach=False)
                R.send({"T": 101, "joint": 5, "rad": rolls[i],
                        "spd": 0, "acc": 10}, wait=0.1)
            except R.SafetyError as exc:
                return {"ok": False, "phase": "execution", "pose": i, "error": str(exc), **report}
    return {"ok": True, "dry_run": DRY_RUN, **report, "waves": times}


@_safe_action
def look_around(radius: float = 200, z: float = 57, n: int = 8) -> dict:
    """Visit camera-down viewpoints on the arm's safe forward circular arc."""
    n = int(n)
    if radius < 120 or not 2 <= n <= 32:
        raise ValueError("radius must be >=120 mm and n must be 2..32")
    angles = [(-1.2 + 2.4 * i / (n - 1)) for i in range(n)]
    poses = [(radius * math.cos(a), radius * math.sin(a), z, LOOK_A3) for a in angles]
    # Pitch down on the centreline first, then enter and traverse the arc
    # continuously; this avoids blending position and pitch near a joint limit.
    centre = (radius, 0.0, z, LOOK_A3)
    result = run_waypoints([HOME_POSE, centre, poses[0], *poses[1:]])
    if result.get("ok"):
        result["poses_visited"] = [list(p) for p in poses]
    return result


@_safe_action
def present(height: float = 200) -> dict:
    """Hold the closed gripper high and forward toward the cameras."""
    return run_waypoints([HOME_POSE, (260.0, 0.0, height, HOME_POSE[3])])


def _number(default=None, minimum=None, maximum=None):
    d = {"type": "number"}
    if default is not None: d["default"] = default
    if minimum is not None: d["minimum"] = minimum
    if maximum is not None: d["maximum"] = maximum
    return d


def _schema(required, **properties):
    return {"type": "object", "properties": properties, "required": list(required), "additionalProperties": False}


ACTIONS = {
    "point_at": (point_at, _schema(("x", "y"), x=_number(), y=_number(), height=_number(60)), "Point down above a table coordinate."),
    "hover_over": (hover_over, _schema(("x", "y", "height"), x=_number(), y=_number(), height=_number()), "Hover above a table coordinate."),
    "nudge": (nudge, _schema(("x", "y", "dx", "dy"), x=_number(), y=_number(), dx=_number(), dy=_number(), height_above_table=_number(15, 10)), "Push an object by a short XY displacement."),
    "sweep": (sweep, _schema(("x0", "y0", "x1", "y1", "height_above_table"), x0=_number(), y0=_number(), x1=_number(), y1=_number(), height_above_table=_number(minimum=10)), "Sweep a straight table-level path."),
    "wave": (wave, _schema((), times={"type": "integer", "default": 2, "minimum": 1, "maximum": 10}, amplitude_rad=_number(0.3, 0.01, 0.6)), "Wave with coordinated base and wrist motion."),
    "look_around": (look_around, _schema((), radius=_number(200, 120), z=_number(57), n={"type": "integer", "default": 8, "minimum": 2, "maximum": 32}), "Visit wrist-camera viewpoints on a forward arc."),
    "present": (present, _schema((), height=_number(200)), "Present the gripper high toward the cameras."),
}


EXAMPLES = {
    "point_at": {"x": 230, "y": 40}, "hover_over": {"x": 220, "y": -60, "height": 80},
    "nudge": {"x": 220, "y": 0, "dx": 35, "dy": 20},
    "sweep": {"x0": 190, "y0": -80, "x1": 270, "y1": 80, "height_above_table": 20},
    "wave": {}, "look_around": {}, "present": {},
}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", required=True, help="plan and validate without I/O")
    parser.add_argument("action", nargs="?", choices=sorted(ACTIONS))
    parser.add_argument("params", nargs="?", help="JSON object overriding the example parameters")
    args = parser.parse_args(argv)
    set_dry_run(True)
    names = [args.action] if args.action else list(ACTIONS)
    ok = True
    for name in names:
        params = dict(EXAMPLES[name])
        if args.params:
            params.update(json.loads(args.params))
        result = ACTIONS[name][0](**params)
        print(json.dumps({"action": name, **result}, sort_keys=True))
        ok = ok and bool(result.get("ok"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())


# Creative extension: beat-timed choreography (dance.py), exposed as motion_dance.
try:
    import dance as _dance
    ACTIONS["dance"] = _dance.ACTIONS["dance"]
except Exception as _e:  # dance is optional; never break the motion layer
    print(f"[motions] dance not loaded: {_e}")
