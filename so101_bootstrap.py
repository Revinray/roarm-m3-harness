"""Venue bootstrap for an SO-101 arm, driven through a running RUA station.

This is the SO-101 counterpart of bootstrap.py. The RoArm version talks JSON to
the ESP32 and uses kin.py for IK. This version uses the RUA station: it reads
state, enables the arm, moves with the station IK and finds the table by touch.

    python so101_bootstrap.py connect             # identify the arm, read state, health
    python so101_bootstrap.py sensors             # idle effort noise + thresholds
    python so101_bootstrap.py cameras             # station cameras + USB camera list
    python so101_bootstrap.py table --yes-motion  # MOVES THE ARM: touch probe + plane
    python so101_bootstrap.py all --yes-motion    # connect sensors cameras table report
    python so101_bootstrap.py report              # summary of the last setup folder

Every step writes setups_so101/<ts>/<step>.json. The live pointer
so101_setup_active.json records the arm serial, station URL and setup folder.
The RoArm files (setup_active.json, cameras.json, logs/teach_points.json) are
never written, so both arms can share one checkout.

The station must run with the arm on hardware, for example:

    rua serve --so101-config-directory ~/so101-arm-configs

Run this file with the Python that has hebbian_rua and pyserial, for example
~/rua/.venv/bin/python.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import shutil
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SETUPS = os.path.join(HERE, "setups_so101")
ACTIVE_PTR = os.path.join(SETUPS, "ACTIVE")
LIVE_POINTER = os.path.join(HERE, "so101_setup_active.json")
ARM_CONFIGS = os.environ.get("SO101_CONFIG_DIR") or os.path.expanduser("~/so101-arm-configs")
STATION_URL = os.environ.get("HEBBIAN_STATION_URL") or "http://127.0.0.1:8792"

Z_HOVER = 0.12          # metres above the station world origin
Z_MIN = 0.005           # never command the tool lower than this while probing
STEP_MM = 3.0           # descent step
RAISE_MM = 40.0         # rise after contact
DEFAULT_LAG_MM = 4.0
DEFAULT_EFFORT = 100.0
PLANE_TOL_MM = 8.0
PROBE_POINTS = [(0.18, 0.0), (0.13, 0.06), (0.13, -0.06)]
STEPS = ("connect", "sensors", "cameras", "table", "report")
# Joint limit conversion, same constants as the SO-101 setup package.
ENCODER_MIDPOINT = 2048
ENCODER_RESOLUTION = 4096
JOINT_NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


# ------------------------------------------------------------------ files
def _j(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except Exception:
        return default


def _w(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f, indent=1)


def setup_dir(new=False):
    os.makedirs(SETUPS, exist_ok=True)
    cur = open(ACTIVE_PTR).read().strip() if os.path.exists(ACTIVE_PTR) else None
    if cur and not new and os.path.isdir(os.path.join(SETUPS, cur)):
        return os.path.join(SETUPS, cur)
    ts = time.strftime("%Y-%m-%d_%H%M%S")
    d = os.path.join(SETUPS, ts)
    arch = os.path.join(d, "previous_live")
    os.makedirs(arch, exist_ok=True)
    if os.path.exists(LIVE_POINTER):
        shutil.copy2(LIVE_POINTER, os.path.join(arch, "so101_setup_active.json"))
    open(ACTIVE_PTR, "w").write(ts)
    print(f"[setup] new setup folder {d}")
    return d


# ------------------------------------------------------------------ arm lookup (no serial open)
def usb_adapters():
    """USB serial adapters as [(device, serial, description)]. Reads metadata only."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [(p.device, p.serial_number, p.description) for p in list_ports.comports() if p.serial_number]


def arm_config(serial: str | None):
    """Load the setup.toml and calibration.json for one controller serial."""
    if not serial:
        return None
    d = os.path.join(ARM_CONFIGS, "arms", serial)
    if not os.path.isdir(d):
        return None
    try:
        import tomllib
        with open(os.path.join(d, "setup.toml"), "rb") as f:
            setup = tomllib.load(f)
    except Exception:
        setup = None
    calib = _j(os.path.join(d, "calibration.json"))
    return {"dir": d, "setup": setup, "calibration": calib}


def joint_radians(steps, sign, offset):
    return sign * (steps - ENCODER_MIDPOINT) * math.tau / ENCODER_RESOLUTION + offset


def limit_radians(config):
    """Joint ranges in radians from calibration.json + setup.toml alignment."""
    if not config or not config.get("calibration") or not config.get("setup"):
        return None
    setup, calib = config["setup"], config["calibration"]
    signs = (setup.get("alignment") or {}).get("joint_signs") or [1] * 5
    offsets = (setup.get("alignment") or {}).get("joint_offsets_radians") or [0.0] * 5
    out = {}
    for i, name in enumerate(JOINT_NAMES):
        c = calib.get(name)
        if not c:
            return None
        out[name] = (joint_radians(c["range_min"], signs[i], offsets[i]),
                     joint_radians(c["range_max"], signs[i], offsets[i]))
    return out


# ------------------------------------------------------------------ steps
async def step_connect(station, arm_name, d, _args):
    from hebbian_rua.client.contract.station_api import ArmMode

    adapters = usb_adapters()
    by_serial = {s: (dev, desc) for dev, s, desc in adapters}
    state = await station.arm(arm_name).state()

    # The station selects the arm. Match its controller to a registry entry by USB serial.
    matched = next(((s, c) for s in by_serial if (c := arm_config(s))), None)
    serial, config = matched if matched else (None, None)

    issues = []
    if state.fault:
        issues.append(f"fault: {state.fault}")
    if state.active_trip:
        issues.append(f"protective trip: {state.active_trip}")
    if any(getattr(i, "kind", "") for i in (state.interlocks or [])):
        issues.append(f"interlocks: {[getattr(i, 'kind', str(i)) for i in state.interlocks]}")
    limits = limit_radians(config)
    out_of_range = []
    if limits:
        for i, name in enumerate(JOINT_NAMES):
            lo, hi = limits[name]
            v = state.measured_joints[i]
            if not lo - 0.035 <= v <= hi + 0.035:
                out_of_range.append({"joint": name, "measured": round(v, 3),
                                     "limit": [round(lo, 3), round(hi, 3)]})
        if out_of_range:
            issues.append(f"joints outside calibrated travel: {out_of_range}")

    out = {
        "station": STATION_URL,
        "arm": arm_name,
        "mode": state.mode.value if isinstance(state.mode, ArmMode) else str(state.mode),
        "fault": state.fault,
        "gripper": state.gripper_opening,
        "joints_rad": [round(v, 4) for v in state.measured_joints],
        "joints_deg": [round(math.degrees(v), 1) for v in state.measured_joints],
        "tool_m": [round(v, 4) for v in state.tool.position] if state.tool else None,
        "limits_rad": {k: [round(a, 3), round(b, 3)] for k, (a, b) in (limits or {}).items()},
        "usb_adapters": [{"device": dev, "serial": s, "description": desc} for dev, s, desc in adapters],
        "controller_serial": serial,
        "config_dir": (config or {}).get("dir"),
        "issues": issues,
        "time": time.strftime("%F %T"),
    }
    _w(os.path.join(d, "connect.json"), out)
    pointer = {"arm": arm_name, "controller_serial": serial, "station": STATION_URL,
               "setup": os.path.basename(d), "updated": time.strftime("%F %T")}
    _w(LIVE_POINTER, pointer)
    print(f"[connect] arm {arm_name} on {serial or 'unknown serial'}, mode {out['mode']}, "
          f"tool {out['tool_m']}")
    if issues:
        raise SystemExit("; ".join(issues))
    return out


async def step_sensors(station, arm_name, d, args):
    arm = station.arm(arm_name)
    rows = []
    for _ in range(args.samples):
        st = await arm.state()
        rows.append({"joints": list(st.measured_joints), "efforts": list(st.measured_joint_efforts),
                     "z": st.tool.position[2] if st.tool else None})
        await asyncio.sleep(args.interval)
    out = {"poses": {"rest": {}}}
    per_joint = {}
    for i, name in enumerate(JOINT_NAMES):
        e = [r["efforts"][i] for r in rows]
        q = [r["joints"][i] for r in rows]
        per_joint[name] = {"effort_mean": round(statistics.mean(e), 2),
                           "effort_std": round(statistics.pstdev(e), 2),
                           "effort_range": round(max(e) - min(e), 2),
                           "joint_std": round(statistics.pstdev(q), 5)}
    zs = [r["z"] for r in rows if r["z"] is not None]
    effort_std = max(v["effort_std"] for v in per_joint.values())
    out["poses"]["rest"] = dict(per_joint)
    if zs:
        out["poses"]["rest"]["tool_z"] = {"mean": round(statistics.mean(zs), 4),
                                          "std": round(statistics.pstdev(zs), 4),
                                          "range_mm": round(1000 * (max(zs) - min(zs)), 2)}
    out["thresholds"] = {
        "effort_jump": round(max(60.0, min(250.0, 8 * effort_std + 40)), 1),
        "lag_mm": DEFAULT_LAG_MM,
        "rule": "effort = clamp(8 * worst idle effort std + 40, 60, 250); lag = 4 mm",
    }
    out["samples"] = len(rows)
    out["time"] = time.strftime("%F %T")
    _w(os.path.join(d, "sensors.json"), out)
    print(f"[sensors] worst idle effort std {effort_std:.1f} -> "
          f"effort jump {out['thresholds']['effort_jump']}, lag {out['thresholds']['lag_mm']} mm")
    return out


def usb_cameras():
    """macOS AVFoundation camera list through ffmpeg. Returns [] when ffmpeg is absent."""
    exe = shutil.which("ffmpeg")
    if not exe:
        return []
    try:
        r = subprocess.run([exe, "-hide_banner", "-f", "avfoundation", "-list_devices", "true",
                            "-i", ""], capture_output=True, text=True, timeout=20)
    except Exception:
        return []
    names, out = [], r.stderr.splitlines()
    import re
    in_video = False
    for line in out:
        if "AVFoundation video devices" in line:
            in_video = True
            continue
        if "AVFoundation audio devices" in line:
            break
        if in_video:
            m = re.search(r"\]\s*\[(\d+)\]\s*(.+)$", line)
            if m:
                names.append({"index": int(m.group(1)), "name": m.group(2).strip()})
    return names


async def step_cameras(station, arm_name, d, _args):
    frames = os.path.join(d, "frames")
    os.makedirs(frames, exist_ok=True)
    names = await station.camera_names()
    got = {}
    for name in names:
        try:
            frame = await station.camera_jpeg(name)
            path = os.path.join(frames, f"station_{name}.jpg")
            with open(path, "wb") as f:
                f.write(frame.jpeg)
            got[name] = path
        except Exception as e:
            got[name] = f"error: {type(e).__name__}: {e}"
    out = {"station_cameras": names, "frames": got, "usb_cameras": usb_cameras(),
           "time": time.strftime("%F %T")}
    _w(os.path.join(d, "cameras.json"), out)
    print(f"[cameras] station {names}, {len(out['usb_cameras'])} AVFoundation device(s)")
    if not names:
        raise SystemExit("the station reports no cameras")
    return out


def _thresholds(d):
    s = _j(os.path.join(d, "sensors.json"), {}) or {}
    th = s.get("thresholds") or {}
    return th.get("lag_mm", DEFAULT_LAG_MM), th.get("effort_jump", DEFAULT_EFFORT)


async def _preview_probe(arm, position):
    """Preview a hover or descent target with a free orientation. No motion."""
    from hebbian_rua.client.contract.station_api import (
        PreviewRefused, ProjectedPoseOutcome, QuaternionOrientation, UnavailableProjection,
    )

    p = await arm.preview_pose(position)
    if isinstance(p, PreviewRefused):
        return None, None, f"preview refused: {p.reason}: {p.detail}"
    if isinstance(p, UnavailableProjection):
        return None, None, f"preview unavailable: {p.reason}"
    if isinstance(p, ProjectedPoseOutcome):
        if not p.within_tolerance:
            return None, None, f"not reachable exactly: {p.reason}"
        return p.pose.position, QuaternionOrientation(quaternion=p.pose.quaternion), None
    return None, None, "preview returned an unknown answer"


async def touch_probe(moving_arm, read_arm, x, y, lag_th, effort_th, speed):
    """Descend at (x, y) in 3 mm steps until the effort jumps or the tool lags the command.

    The preview picks the orientation. The descent keeps that orientation, so the
    solver does not re-aim the wrist on every step.
    """
    pos, ori, why = await _preview_probe(read_arm, [x, y, Z_HOVER])
    if why:
        return {"contact": False, "error": why, "trace": []}
    hover = await moving_arm.move_to_pose(pos, ori, max_joint_speed=speed)
    if not hover.completed:
        return {"contact": False, "error": f"hover move: {hover.detail}", "trace": []}
    st = await read_arm.state()
    base = list(st.measured_joint_efforts)
    trace, contact, hits = [], False, 0
    z = Z_HOVER
    while z > Z_MIN:
        z = max(round(z - STEP_MM / 1000, 4), Z_MIN)
        _pos, _ori, why = await _preview_probe(read_arm, [x, y, z])
        if why:
            trace.append({"z_cmd": z, "stop": why})
            break
        target = [x, y, z]     # keep the probe line vertical; the orientation stays fixed
        res = await moving_arm.move_to_pose(target, ori, max_joint_speed=speed)
        st = await read_arm.state()
        z_meas = st.tool.position[2] if st.tool else None
        jump = max(abs(e - b) for e, b in zip(st.measured_joint_efforts, base))
        lag_mm = None if z_meas is None else 1000 * (z_meas - z)
        trace.append({"z_cmd": round(z, 4), "z_meas": None if z_meas is None else round(z_meas, 4),
                      "lag_mm": None if lag_mm is None else round(lag_mm, 2),
                      "efforts": [round(e, 1) for e in st.measured_joint_efforts],
                      "jump": round(jump, 1), "outcome": res.outcome.value})
        hit = (lag_mm is not None and lag_mm > lag_th) or jump > effort_th
        hits = hits + 1 if hit else 0
        if hits >= 2:
            contact = True
            break
        if not res.completed:
            trace.append({"z_cmd": round(z, 4), "stop": res.detail})
            break
    if contact:
        up, ori_up, _ = await _preview_probe(read_arm, [x, y, z + RAISE_MM / 1000])
        if up:
            await moving_arm.move_to_pose([x, y, z + RAISE_MM / 1000], ori_up, max_joint_speed=speed)
    return {"contact": contact, "z": round(z, 4), "trace": trace}


def fit_plane(points):
    """Least squares z = a*x + b*y + c for 3 or more points. Falls back to the mean."""
    if not points:
        return None
    if len(points) < 3:
        return {"a": 0.0, "b": 0.0, "c": statistics.mean(p[2] for p in points), "n": len(points)}
    sx = sum(p[0] for p in points); sy = sum(p[1] for p in points); sz = sum(p[2] for p in points)
    sxx = sum(p[0] ** 2 for p in points); syy = sum(p[1] ** 2 for p in points)
    sxy = sum(p[0] * p[1] for p in points); sxz = sum(p[0] * p[2] for p in points)
    syz = sum(p[1] * p[2] for p in points); n = len(points)
    m = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]]
    rhs = [sxz, syz, sz]
    try:
        a, b, c = _solve3(m, rhs)
    except ZeroDivisionError:
        return {"a": 0.0, "b": 0.0, "c": sz / n, "n": n}
    resid = [abs(p[2] - (a * p[0] + b * p[1] + c)) * 1000 for p in points]
    return {"a": a, "b": b, "c": c, "n": n, "residual_mm": [round(r, 2) for r in resid]}
def _solve3(m, rhs):
    (a, b, c), (d, e, f), (g, h, i) = m
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-12:
        raise ZeroDivisionError("singular")
    inv = [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
           [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
           [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]
    return tuple(sum(inv[r][k] * rhs[k] for k in range(3)) for r in range(3))


async def _joints_still(arm, seconds=1.0, tol=0.02):
    """True when the measured joints change little over `seconds`. Catches a hand on the arm."""
    a = list((await arm.state()).measured_joints)
    await asyncio.sleep(seconds)
    b = list((await arm.state()).measured_joints)
    return max(abs(x - y) for x, y in zip(a, b)) <= tol


async def step_table(station, arm_name, d, args):
    from hebbian_rua.client.contract.station_api import ArmMode

    lag_th, effort_th = _thresholds(d)
    arm = station.arm(arm_name)
    out = {"points": [], "lag_mm": lag_th, "effort_jump": effort_th, "time": time.strftime("%F %T")}
    st = await arm.state()
    if not await _joints_still(arm):
        raise SystemExit("the arm is moving now (torque is off and someone may hold it). "
                         "Keep it still, then run the table probe again")
    if args.points:
        points = list(args.points)
    else:
        points = list(PROBE_POINTS)
    try:
        async with station.holding_lease("so101 venue bootstrap") as lease:
            moving = lease.arm(arm_name)
            if st.mode is not ArmMode.holding:
                res = await arm.enable()
                if not res.completed:
                    raise SystemExit(f"could not enable the arm: {res.detail}")
            for x, y in points:
                print(f"[table] probe {x:.3f}, {y:.3f}")
                res = await touch_probe(moving, arm, x, y, lag_th, effort_th, args.speed)
                res["xy"] = [round(x, 4), round(y, 4)]
                out["points"].append(res)
                if res.get("contact"):
                    st2 = await arm.state()
                    res["contact_xyz"] = [round(x, 4), round(y, 4),
                                          round(st2.tool.position[2], 4) if st2.tool else res["z"]]
            await moving.rehome()
    except Exception as e:
        out["error"] = f"{type(e).__name__}: {e}"
        _w(os.path.join(d, "table.json"), out)
        raise
    contacts = [p["contact_xyz"] for p in out["points"] if p.get("contact_xyz")]
    out["contact_points"] = contacts
    out["plane"] = fit_plane([(p[0], p[1], p[2]) for p in contacts])
    st = await arm.state()
    out["tool_end"] = [round(v, 4) for v in st.tool.position] if st.tool else None
    _w(os.path.join(d, "table.json"), out)
    n = len(contacts)
    if out["plane"]:
        print(f"[table] {n} contact point(s), plane z = {out['plane']['a']:.3f}x + "
              f"{out['plane']['b']:.3f}y + {out['plane']['c']:.4f}")
    else:
        print("[table] no contact point")
    return out


async def step_report(station, arm_name, d, _args):
    out = {}
    for name in STEPS:
        path = os.path.join(d, f"{name}.json")
        if os.path.exists(path):
            out[name] = _j(path)
    _w(os.path.join(d, "report.json"), out)
    print(f"[report] setup {os.path.basename(d)}")
    for k, v in out.items():
        if k == "connect":
            print(f"  connect: arm {v.get('arm')}, serial {v.get('controller_serial')}, "
                  f"mode {v.get('mode')}, issues {v.get('issues')}")
        if k == "sensors":
            print(f"  sensors: {v.get('samples')} samples, thresholds {v.get('thresholds')}")
        if k == "cameras":
            print(f"  cameras: station {v.get('station_cameras')}")
        if k == "table":
            print(f"  table: {len(v.get('contact_points') or [])} contact(s), plane {v.get('plane')}")
    return out


STEP_FUNCS = {"connect": step_connect, "sensors": step_sensors, "cameras": step_cameras,
              "table": step_table, "report": step_report}


async def run(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("steps", nargs="+", choices=[*STEPS, "all"])
    ap.add_argument("--new", action="store_true", help="start a new setups_so101/<ts>/ folder")
    ap.add_argument("--arm", default=None, help="arm name (default: the station's only arm)")
    ap.add_argument("--station", default=STATION_URL)
    ap.add_argument("--yes-motion", action="store_true", help="allow the table probe to move the arm")
    ap.add_argument("--points", nargs="*", type=float, help="table probe points as X,Y metres")
    ap.add_argument("--samples", type=int, default=15)
    ap.add_argument("--interval", type=float, default=0.2)
    ap.add_argument("--speed", type=float, default=0.3, help="max joint speed, rad/s")
    args = ap.parse_args(argv[1:])

    steps = list(STEPS) if "all" in args.steps else [s for s in args.steps]
    if "table" in steps and not args.yes_motion:
        print("[table] skipped: pass --yes-motion to touch-probe the table (the arm moves)")
        steps.remove("table")
    if args.points:
        args.points = [tuple(args.points[i:i + 2]) for i in range(0, len(args.points), 2)]

    from hebbian_rua import StationClient
    from hebbian_rua.client.station_types import LeaseHeldElsewhere  # noqa: F401  (raised below)

    d = setup_dir(new=args.new or "all" in args.steps)
    errors = {}
    async with StationClient(server=args.station) as station:
        arm_name = await station.resolve_arm_name(args.arm)
        for st in steps:
            t0 = time.time()
            print(f"\n===== {st} =====")
            try:
                await STEP_FUNCS[st](station, arm_name, d, args)
                errors.pop(st, None)
            except LeaseHeldElsewhere as e:
                errors[st] = f"lease held elsewhere: {e}"
                print(f"[{st}] FAILED: {errors[st]}")
            except SystemExit as e:
                errors[st] = str(e)
                print(f"[{st}] FAILED: {e}")
                if st == "connect":
                    break
            except Exception as e:
                errors[st] = f"{type(e).__name__}: {e}"
                print(f"[{st}] FAILED: {errors[st]}")
                if st == "connect":
                    break
            print(f"[{st}] {time.time() - t0:.0f} s")
    _w(os.path.join(d, "errors.json"), errors)
    if "all" in args.steps:
        async with StationClient(server=args.station) as station:
            await step_report(station, await station.resolve_arm_name(args.arm), d, args)
    return 1 if errors else 0


def main(argv=None):
    try:
        return asyncio.run(run(argv or sys.argv))
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
