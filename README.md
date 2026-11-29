# RoArm-M3 × Gemini: an LLM that drives a real arm through skills only

Gemini drives a real Waveshare RoArm-M3 using **high-level skills only**: `locate`, `check_scene`, `pick`, `place`,
`look`, `motion_wave` and so on. It never sends a coordinate or a joint angle. This follows the smolagents idea that
"the LLM doesn't do any basics". Poses are either taught by hand or generated from the cameras. Each pose stores a
**scene memory** (where and how the object sat), and the skills check it before acting and confirm it afterwards.
Under the skills is our own calibrated IK, plus safety checks on every intermediate pose and descents that stop on
contact. Next to the skills is a **self-healing pick loop**: after each failure it names the cause, changes one
parameter and tries again.

**Pitch: we turn an LLM's one-off improvisations into verified, repeatable robot skills.** Gemini acts only
through tiered tools (L0 primitives, L1 skills, L2 tasks). Non-LLM code scores every outcome with cameras and
sensors. Sequences that keep succeeding are promoted to trusted skills, and low-level parameters (grasp offset,
wrist direction, table and camera calibration) tune themselves from the same scores. At the venue the arm set
itself up in about 20 minutes with no tape measure. Read the pitch in [docs/pitch.md](docs/pitch.md) and the
technical approach in [docs/approach.md](docs/approach.md).

Built for the Hebbian Robotics × Google DeepMind (Gemini Robotics) hackathon, 29 Nov 2026. The full engineering log is in [NOTES.md](NOTES.md).

## What it has done (measured on the real arm)

| Date | Result | Evidence |
|---|---|---|
| 2026-11-25 | Our own FK/IK fitted from 27 poses (1.4 mm rms vs firmware xyz). Closed-loop `move_xyz` reached all 5 test targets within **0.5–1.9 mm** | `kin.py`, `logs/ik_test.json` |
| 2026-11-25 | Joint error turned out to be direction-dependent backlash, not sag. Ending every move "downhill" cut elbow error from 0.05 to 0.007 rad | `logs/sag_samples.json` |
| 2026-11-28 | **Table found by touch, sensor-only.** The tip stops following the command, or the joint load jumps. 10 spots gave z ≈ −118…−124 mm | `probe_table.py`, `logs/teach_points.json` |
| 2026-11-28 | Guarded descent: aimed 15 mm into the mat, it stopped at the surface (lag +7.4 mm, load +206) and backed off | `roarm.guarded_descent` |
| 2026-11-28 | Open-vocabulary perception: Grounding DINO + SAM 2.1 on an RTX 3090 found the "teal mints box" with score 0.80. Warm detect takes about 200 ms | `perception/` |
| 2026-11-28 | **Pick-and-place 1–2:** the `autoresearch.py` loop carried the box pick→drop and then drop→pick, 1 trial each, starting from a measured +5/+26 mm object shift | `logs/trials.jsonl` |
| 2026-11-28 | **Pick-and-place 3 (Sonnet in the seat, HTTP only):** *"Pick up the teal mints box and put it on the drop spot, then go home"*. 8 calls: list_poses → locate → check_scene → pick (lift confirmed 2/2) → place (confirmed) → home → locate. The box ended at (195, −214) vs the drop pose (216, −203), standing | `logs/server_calls.jsonl` |
| 2026-11-28 | **Pick-and-place 4 (Gemini 4 Neon High via agy):** *"The teal mints box is on the drop spot. Put it back on the pick spot, then go home."* 8 calls, 349 s, lift confirmed 3/3. A camera confirmed the box standing on the tape mark | `logs/server_calls.jsonl` |

**4/4 real pick-and-place runs** on 2026-11-28, two of them driven by an LLM from a plain-language instruction.
Before that, `motions.py` actions (present, wave, point_at, hover_over, sweep, look_around) were run live, streamed
as one serial session. `present` went from 125 s to 33 s.

## Architecture

```
  Gemini (agent.py)  /  any LLM client (agy, Claude, curl)
        │  HTTP JSON:  GET /skills  ·  POST /call {"skill","args"}  ·  GET /image?path=
        ▼
  server.py  ── one lock (single serial port), arg/enum validation, logs/server_calls.jsonl
        ▼
  skills.py  ── the ONLY LLM-facing layer: status home list_poses goto gripper pick place look
     │          find_color locate cameras check_scene (+ operator-only save_pose / teach_pose)
     ├── motions.py      lv1: parameterised smooth actions → motion_<name> tools
     ├── autoresearch.py lv2: self-healing pick loop → logs/trials.jsonl
     └── scene.py        scene memory: snapshot / compare / moved_or_lifted ──┐
        ▼                                                                   │ HTTP :8770
  roarm.py + kin.py ── own IK, every pose checked (limits, sag, keep-outs,  │
        │              joint ranges), guarded descent, streamed paths       ▼
        ▼ serial 115200 JSON (Windows Python)       perception/server.py (WSL, RTX 3090)
  RoArm-M3 ESP32 (COM4)                             Grounding DINO base + SAM 2.1 large
                                                    ▲
  4 USB webcams: wrist (on gripper), side, back, front ── frames ──┘ (locate, scene)
```

- The COM port and the webcams are visible only to Windows. Everything that touches hardware runs under **Windows
  Python 3.12** (`pyserial`, `opencv-python`, `numpy`). The thin WSL wrappers `./arm`, `./skill` and `./bootstrap` call it.
- Pose names reach the model as a JSON-schema `enum`, so it cannot invent poses. Safety errors come back as
  `{"ok": false, "hint": "..."}` in plain language, and models have used that to recover by themselves.

## Autonomy levels (Samuel's framing)

| Level | What | Files |
|---|---|---|
| lv1 | Parameterised smooth actions. The whole path is planned and safety-checked before the first move | `motions.py` (`ACTIONS`), exposed as `motion_*` tools by `server.py`; [docs/motions.md](docs/motions.md) |
| lv2 | Self-healing pick loop: observe → propose → pick → classify (missed / pushed / slipped / blocked / toppled / success) → one explainable update | `autoresearch.py`, `measure_shift.sh`, writes `logs/trials.jsonl` |
| lv3 | Small learned final-approach policy (wrist crop + proprio → bounded residual), run in ONNX inside the skill layer | **not built yet**. Data: `logs/trials.jsonl`. Plan: [docs/levels.md](docs/levels.md) |

The LLM is the planner on top of all three. [docs/harness.md](docs/harness.md) describes the HTTP surface and how it maps onto RUA/ORA.

## Quickstart

### 1. Hardware checklist
- Plug in **12 V DC and switch the base power switch ON before USB.** USB alone powers only the ESP32. If boot prints
  `Init failed` (`v=0`), switch the power on and reboot (RTS pulse / `./bootstrap connect`).
- Use the **second USB-C port** on the base: CP2102N serial `10E98346…`, usually COM4. The other port (`FC00606F…`, COM3) is silent.
- Keep the area **behind and right of the base clear**. Torque-off makes the arm fall backward fast (see Safety).
- Cameras: 4 USB webcams (wrist on the gripper, plus side / back / front). Windows DSHOW indices change when cables
  are replugged, so `./bootstrap cameras` re-identifies them into `cameras.json`.
- Check: `./arm status` should show about 12 V, torque on, and sane joint angles.

### 2. New-venue setup (hands-free)
```bash
./bootstrap all       # connect → sensors → cameras → table (touch probe) → cam_calib (homography) → survey → report
./bootstrap auto_pose "teal foam cube" pick_spot [--height 20] [--no-touch]   # pose generated from cameras
./skill teach_pose drop_spot "release spot"   # or teach by hand: torque off, place the gripper, Enter
./skill record_scene pick_spot                # attach a scene reference to an existing pose
```
Each step writes `setups/<timestamp>/` and activates its result in the live files (`setup_active.json`,
`cameras.json`, `logs/teach_points.json`, `logs/homography.json`). The previous live files are archived.
`./bootstrap plan` prints the table-probe plan without moving the arm. The wrapper starts the perception server if it is down.

### 3. Perception server (WSL, CUDA GPU)
```bash
cd perception && uv sync && .venv/bin/python server.py   # http://127.0.0.1:8770, ~2 GB weights on first run
```

### 4. Skill server (Windows Python)
```bash
python server.py              # real arm, 127.0.0.1:8765
python server.py --lan        # reachable from other laptops
python server.py --mock       # no hardware: fake skills, placeholder images, motions on the dry-run backend
```

### 5. Agent
```bash
pip install google-genai
export GEMINI_API_KEY=...                       # or GOOGLE_API_KEY
export GEMINI_MODEL=gemini-3.8-flash            # default; override with --model
python agent.py --list-models
python agent.py "Pick up the teal cube and put it on the drop spot, then go home" --server http://WINBOX:8765
python agent.py "..." --mock                    # laptop without the arm
python agent.py "..." --dry-run                 # print schema + prompt + scripted plan, no Gemini call
```
Any other client can drive it the same way: `GET /skills`, then `POST /call`. pick/place block for 48–80 s, so set
the HTTP timeout to ≥ 120 s. From WSL, use `curl.exe … </dev/null`. The rest of the CLIs need no hardware:
`python motions.py --dry-run`, `python autoresearch.py --mock`, and `ROARM_MOCK_PICK_FAILS=N` on the mock server to test retries.

## Safety design

- **Every pose is checked before the arm moves.** `move_joints` runs FK on every intermediate pose (tip step ≤ 20 mm)
  and checks it against the joint ranges (b ±2.6, s −0.85…0.75, e 1.25…2.85, t −0.8…1.2 rad, all verified by probes),
  the minimum radius of 120 mm from the base axis, the floor (taught table plane + 25 mm), and keep-out planes 50 mm
  from taught obstacles. The same check runs again on a **sag-predicted** pose (worst-case gravity sag + 10 mm margin).
- **Loads are watched:** any joint load above 400 raw, or torque reported off on a joint, raises `SafetyError`.
- **Final descents are guarded by contact.** They move in 5 mm steps, stop when the tip lags the command by more than
  4 mm twice or the load jumps by more than 120, and then back off 25 mm. During the descent, `move_xyz` keeps
  re-aiming in a closed loop, so the tip ends at the taught height even though the joints sag.
- **`grasp_mode()` covers only the final slow descent onto a known object.** It lowers the floor margin to table
  + 10 mm (3 mm inside pick/place) and drops the sag margin. The normal margins always come back on exit.
- **Torque-off is not an E-stop.** From home the arm swings backward fast, with about 4.4 s of no feedback. Automatic
  paths never release torque. Teach mode asks the user to hold the forearm, and it re-enables torque only after
  setting each goal to the measured pose, so nothing jumps. The E-stop is the 12 V switch.
- **The LLM never sees coordinates.** It gets named poses (an enum) and skills that validate their own arguments.
  pick checks the scene before it descends (`"object not where it was taught"` → no motion).

## Known limitations and next steps

- **Props:** the 75 × 15 mm mints box is top-heavy and tips at the lightest touch. 32 mm AprilCube targets are being
  printed (`print/cube_A..C`). The best props are 3–5 cm tall, about 3 cm wide and grippy.
- **Perception:** cam-4 table homography error is about 10 px rms, and y resolves poorly (~2 mm/px, ~50 mm bias seen).
  The `held_visual` wrist-cam check is advisory only, because it has given false negatives. There is no depth camera.
- **lv2 classifier:** it does not clearly separate a box carried in the gripper from one knocked off its spot. A
  "held in gripper" camera check is needed.
- **lv3:** the learned final-approach policy is designed but not trained.
- **RUA integration:** the hackathon stack is Hebbian RUA + Gemini. Samuel's Rust driver `hebbian-roarm-m3` has our
  patch branch **`roarm-safety-fixes`** (in `vendor/hebbian-roarm-m3`, see `CHANGES_ROARM_SAFETY.md`). It adds
  enable-from-torque-on, goal = measured pose before torque-on, no automatic torque-off, DTR/RTS held low, verified
  joint limits and a 400-raw load abort. Next: a TCP serial bridge from Windows COM4, then a RUA `Plant` adapter
  and profile. The `/skills` surface can also be exposed to a RUA Gemini loop as tools. See [docs/hackathon_research.md](docs/hackathon_research.md).
- The root folder still holds one-off experiment scripts (`exp_*.py`, `pick*.py`, `probe_*.py`, `fit_*.py`) from calibration.
  They are kept for provenance, and none of them is part of the skill path.

## Repo layout (main files)

`roarm.py` serial, safety, motion · `kin.py` FK/IK · `skills.py` skill layer · `server.py` HTTP bridge · `agent.py`
Gemini loop · `motions.py` lv1 · `autoresearch.py` lv2 · `scene.py` scene memory · `bootstrap.py` venue setup ·
`perception/` GPU detector server · `poses.json` taught poses · `docs/` design notes · `NOTES.md` lab log.

## What not to commit (`.gitignore`)

```
captures/            # camera frames, ~130 MB
setups/*/cams/       # per-setup camera frames
setups/*/traces/
logs/scenes/
logs/*.jsonl         # call and trial logs (keep a small sample for evidence if wanted)
logs/archive_*/
perception/.venv/    # ~5.7 GB CUDA env
vendor/              # separate git repo (hebbian-roarm-m3), link it instead
__pycache__/
*.pyc
.claude/
```
