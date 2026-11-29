# SO-101 venue bootstrap

`so101_bootstrap.py` is the SO-101 counterpart of `bootstrap.py`. It runs the
same venue setup steps against a running RUA station. The RoArm version talks to
the ESP32 over serial and uses `kin.py` for IK. This version uses the station:
it reads state, enables the arm, moves with the station IK and finds the table
by touch.

Both arms can share one checkout. This tool writes `setups_so101/` and
`so101_setup_active.json`. It never writes the RoArm live files
(`setup_active.json`, `cameras.json`, `logs/teach_points.json`).

## Preconditions

1. The station runs with the arm on hardware. Example:
   `rua serve --so101-config-directory ~/so101-arm-configs`.
2. The arm has a registry entry in `~/so101-arm-configs/arms/<usb-serial>/`.
3. Run the tool with a Python that has `hebbian_rua` and `pyserial`. The default
   is `~/rua/.venv/bin/python`.

## Steps

```sh
./so101-bootstrap connect              # identify the arm, read state, check limits
./so101-bootstrap sensors              # idle effort noise, then thresholds
./so101-bootstrap cameras              # station cameras and USB camera list
./so101-bootstrap table --yes-motion   # MOVES THE ARM: touch probe and plane fit
./so101-bootstrap report               # summary of the active setup folder
./so101-bootstrap all                  # connect sensors cameras report
```

Each step writes `setups_so101/<timestamp>/<step>.json`. The table step writes a
full per-step trace: commanded z, measured z, lag in millimetres and the joint
efforts.

## What changed from the RoArm bootstrap

| Area | RoArm | SO-101 |
| --- | --- | --- |
| Transport | JSON lines on COM4 at 115200 | RUA station HTTP, port 8792 |
| Port owner | This process | The station process |
| Kinematics | `kin.py`, arm frame in mm | Station IK, world frame in metres |
| Torque | `T:210` command | Station lease and `arm.enable()` |
| Safety limits | `roarm.check_pose` | Station limits, trips and interlocks |
| Contact signal | Tip lag plus joint load | Tool z lag plus joint effort |
| Cameras | Four USB webcams | Station cameras (wrist here) |

## Limits of this port

- The station exposes one wrist camera on this arm. The RoArm steps `cam_calib`
  and `survey` need three or four fixed cameras and the perception server. They
  are not ported.
- The table probe needs the arm to point down. The station solver must find a
  pose within 2 mm of the hover target. The probe skips a point when the
  preview says the pose is out of reach.
- The tool frame is the midpoint between the fingers. With a tilted wrist the
  fingers touch the table before the tool frame reaches z = 0. Read the traces,
  not only the reported z.
- Idle effort noise is zero while torque is off. Run `sensors` with the arm
  holding, or accept the default effort threshold of 60.
