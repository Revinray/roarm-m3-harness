# New venue: hands-free setup (bootstrap.py)

Run everything from WSL in `~/roARM-M3`. `./bootstrap` starts the GPU perception server if it is down, then runs
`bootstrap.py` under Windows Python (via `winpy.sh`). Results go to `setups/<ts>/`, which is then made active;
the live files it replaces are copied to `setups/<ts>/previous_live/`. **Restart server.py / agent sessions afterwards**
(they read the port, table and cameras once, at import).

## Before you start (2 min)
1. 12 V plugged in **and** the power switch on the base ON. Use the data USB-C on the base (CP210x).
2. Plug in the webcams. At least 2 should see the table around the arm (low oblique views work best).
3. Clear a ring 15–26 cm around the base, about 250° wide. Note any props you leave in it for `--avoid`.

## One command (≈ 17–20 min)
```bash
./bootstrap all --avoid 240,-66,70     # --avoid x,y[,r] mm, ';'-separated: keep probes off known props
```
| step | what it does | time |
|---|---|---|
| connect | finds the COM port that answers `{"T":1051}`; refuses < 11 V; RTS reset if init failed; torque on with no jump | 5 s |
| sensors | idle load noise + a clear-air descent → contact thresholds | 45 s |
| cameras | DirectShow 0–8; drops static (privacy) images; wrist = biggest change on a ±0.5 rad roll; names wrist/front/side/back (kept if the view matches the last setup, else front = the camera that sees the arm best; override `--names front=4,side=2,back=3`) | 60 s |
| table | 12 touch probes (r 165/215/255, base ±1.25), contact rule from the last contact_test (now load jump > 100 OR rel. lag > 6 mm, 2 mm steps near the table); skips objects (contact outside z −145…−95) and wrist-cam "object under tool"; plane+radial fit | 12–15 min |
| cam_calib | tip pixel per contact by 4 methods; RANSAC homography per camera; keeps a camera's old H if its view is unchanged and the old H is better | 30 s |
| survey | GPU obstacles from fixed cams (table xy) + wrist look-around → `logs/survey.json` (report only) | 2 min |

Other steps: `contact_test X,Y` (9 touches, picks the contact rule), `contact_eval` (re-score, no motion),
`table --refit` (no motion), `home`, `report`, `plan` (shows probe points, no motion). `--new` = new setup folder.

## Measured on the current setup (2026-11-28)
| item | result |
|---|---|
| contact rule (3 touches × 3 step sizes, run twice) | load/OR: z −116.9 ± 0.0 mm (0.0 vs the touch-fit table, +0.8 vs the hand plane); lag-only 1.6–3.5 mm deeper at 1.7–2× the press load |
| table | 12/12 contacts, plane+radial rms 0.73 mm (plane alone 1.9); within ±1.3 mm of the hand plane |
| front homography | open/close diff: box 15.6 mm off, leave-one-out 14 mm; the hand H stays active (2.5 mm, but the reference came from it) |
| side / back | side LOO 33 mm (grazing view); back: no valid fit; GPU "gripper" box method: 50–290 mm, rejected |
| auto_pose | top-touch height right (box lying, top −78.6); pick FAILED (closed on air, box tipped): roll/centre not trusted yet |

## Pick pose without hand-teaching (experimental)
`./bootstrap auto_pose "teal mints box" box_spot [--height MM] [--no-touch]`, then check it on camera before `./skill pick box_spot`.
Safer at the venue: hand-teach with `./skill teach_pose NAME` and use auto_pose only for the height.

## If a step fails
- **connect: no RoArm**: try the other USB-C, or install the CP210x driver. **< 11 V**: switch on 12 V and the base switch, then rerun.
- **cameras: no wrist** (change ratio < 2×): replug the wrist cam and rerun with the arm at home. Edit `cameras.json` by hand if needed.
- **table < 3 contacts**: objects or the table edge are in the ring. Clear it or add `--avoid`. Per-step traces are in `setups/<ts>/traces/`.
- **cam_calib: camera not accepted** (needs ≥ 5 inliers, rms < 20 px, LOO < 40 mm): it can't see the tip at contact. Aim it lower at the ring and rerun `table` then `cam_calib`. See `setups/<ts>/calib_vis/`.
- **perception down**: `perception/.venv/bin/python perception/server.py &`.
- **Arm left low**: `./bootstrap home`. It rises with a feasible tool angle, then makes a checked move to home.
- **Roll back**: copy `setups/<ts>/previous_live/*` back to the repo root (`cameras.json`, `setup_active.json`) or to `logs/` (the rest).
