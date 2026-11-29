# RoArm-M3 — setup notes & findings

Living log of how this arm is wired up and what we've learned. Newest findings at the bottom of each section.

## ⚠ SETUP 2 (2026-11-28): arm moved + 4 USB webcams

- Arm relocated by the user; **all setup-1 geometry is invalid** → archived to `logs/archive_setup1_2026-11-25/` (table plane, screen/laptop keep-outs, affine + DLT camera models). With no `teach_points.json`, `check_target` falls back to the flat 60 mm floor and x ≤ 400. Arm-intrinsic calibration (FK fit, joint ranges, backlash approach, grip table) still valid.
- Cameras (DSHOW index → view, first look): 0 laptop built-in (privacy/lock image), 1 curtain (mis-aimed?), 2 wide side view of arm + table, 3 close view from the other side, 4 front-ish view with monitor. Mints box standing upright mid-table.
- Found arm with **torque OFF**, nearly vertical (s −0.40, e 0.34, tip (58, 8, 487)).
- Next: torque on at current pose (when user clear) → home → re-teach table (+ any obstacles) → per-camera DLT from tape-tip poses → triangulate objects from ≥ 2 views (fixes the single-camera depth problem behind picks 1–5).

### Setup 2 progress (2026-11-28 evening)

- Booted with "Init failed" (servo power off at boot) → RTS reboot homed it. Torque was off & arm vertical when found.
- Limits: `MIN_RADIUS_MM` 120 from the base axis replaces x ≥ 120 (user "free reign"); base range ±2.6; y ±300; **provisional floor z ≥ −50** (base sits on the table, so table z in arm frame ≈ −115…−129 as in setup 1 → ≥ 65 mm margin).
- **Wrist cam (cam 1)** looks along the tool axis (home: straight ahead). Best look-down pose: s −0.1, e 1.75, t 1.2 → tool 2.93, tip z ≈ 57. `scan_high.py` sweeps base and colour-checks; `find_color.py` (teal, min area ≥ 3000 to reject teal tape bits/screwdriver).
- Arm sits at a **table corner**: beyond |b| ≈ 1.4 the wrist cam sees floor/bed. In front (|b| < 1.2): dock, Omada switch, 2 laptops, tripod webcam — obstacles ~100–250 mm beyond the tip at r ≈ 170–250.
- **Box found** with the look-down sweep at the bottom of cam-1 frames for b −0.6…+0.3 → it stands **~10–12 cm in front of the base** (servo estimate tip ≈ (90–110, −30) to centre it). Wrist-cam image Jacobian at tool 2.88, z 57: +x → +3.6 px/mm image-down; +y → +6.2 px/mm image-right (`servo.py`, `logs/servo_last.json`).
- Grasping at r ≈ 100–140 needs elbow 2.5–3.0 (verified only to ~2.1) → either probe elbow range carefully near the column, or move/nudge the box out to r ≈ 200–250.
- External cams 2–4 see the base/table but not the space above z ≈ 90 → tip-based calibration needs low poses.

### Setup 2 — table, homography, skills, harness (2026-11-28 night)

- **Table by touch** (`probe_table.py`: descend 4 mm steps, contact = tip stops following ≥ 2 steps or big load jump; sag check off inside the probe only): z ≈ −118…−124 at 10 spots → `logs/teach_points.json['table']` (source: touch probe). Floor = table + 25 again.
- Ranges widened under "free reign": elbow ≤ 2.85 (folds to 3.03 unpowered), shoulder ≤ 0.65, base ±2.6, radius ≥ 120.
- **Cam 4 table homography** (`fit_homog.py`, `logs/homography.json`): 6 touch contacts hand-labelled, rms ≈ 10 px. Located the fallen box at (219, −113); **touch confirmed** (contact z −105 = box top vs table −121).
- Probes with a tilted tool (a3 2.6) knocked the standing box over — the jaw body hits before the tip. Use a3 ≥ 2.9 for touch.
- Flat-box pick (`pick_flat.py`) missed: open-loop joint descent sagged 10–13 mm low (and likely outward), fixed jaw landed on the box edge and the moving jaw pushed it away. **Fix: keep move_xyz closed-loop during the final descent** (sag check off, contact guard on). A flat 15 mm box is a poor test object — prefer a 30–50 mm tall, ~30 mm wide, grippy prop.
- **Skill layer `skills.py`** (status, home, list_poses, save_pose, goto, gripper, pick, place, look, find_color) + **`server.py`** (HTTP /skills /call /image, `--mock`, `--lan`) + **`agent.py`** (Gemini function-calling loop, images fed back, `--server`, `--dry-run`) + `docs/harness.md`. Agent/server tested in mock only; no real Gemini key yet; `poses.json` not taught yet.

- **Closed-loop final descent works**: `pick_flat2.py` reached every target within 0.4–1.5 mm down to table + 4 mm (move_xyz in grasp mode, SAG_CHECK off, floor margin 3). Pick still failed: the flat box had been rotated by the previous touch probe, so the jaws closed on air and the moving jaw swept it. Lesson: **measure the object pose right before grasping and never touch-probe the object you're about to pick** (touch only the table); prefer standing/taller props at a taught spot.

### Hand-taught poses + first real picks (2026-11-28 late)

- `./skill teach_pose NAME "desc"` (torque off, user places gripper, Enter saves; torque back on via hold_here). Taught `pick_spot` (260,−27,−97, roll −1.57, g 2.60) and `drop_spot` (216,−203,−104, roll −2.37) — drop needs shoulder 0.68 → JOINT_RANGE s ≤ 0.75.
- pick/place/goto now: rise straight up first if starting low; restore taught roll; open only taught g − 0.15 (wide opening sweeps the crocodile jaw into the object); final descent in grasp mode with floor margin 3 mm (closed-loop re-aims dip below taught z to cancel sag).
- Recorded pick (`rec_pick.py`, captures/rec_cam4.jpg): the jaws came down **on top of** the box (it had been re-stood ~1 cm off the taught spot) → pressed, elbow load −563 safety stop, box toppled on retreat. Wrist roll 0 copy was wrong: the user taught the box "sideways" and the taught roll already matched.
- **`R.guarded_descent()`** added: 5 mm steps, sag offset learned on first step, stops when the tip lags > 4 mm twice or load jumps > 120, backs off 25 mm. Tested: clear descent reached table+5; aiming 15 mm into the mat stopped at the surface (lag +7.4, load +206) and backed off. → wire into pick/place final descent.
- GPU perception (perception/, Grounding DINO + SAM 2.1 on the 3090, server :8770) works: "teal mints box" 0.80 on the front cam, ~3 s/inference after a 10 s load.
- User intent: poses must store WHERE/HOW the object was placed and verify before acting / confirm after (scene memory — being built in scene.py).
- **Scene memory `scene.py`** (stdlib core, works in Windows + WSL Python; models stay in perception/server.py). `snapshot` (per camera: DINO best detection ≥ 0.40 → SAM mask → centroid, area, long-axis angle, aspect, cam-4 table xy), `compare` (same only if every camera that saw it in ref still sees it within 15 px / 12° / area ×0.7–1.43 / aspect ×1.4), `object_moved_or_lifted` (majority of cams: gone / moved > 25 px / bbox bottom rose > 20 px), `object_near` (cam-4 footprint within r of pose xy; y is poorly resolved, ≈2 mm/px, ~50 mm bias seen → r 90). Offline on stored frames: mat vs gv2/graspview same; play0 (box turned about vertical) → front shape 1.96→3.63; afterpick (knocked over) → moved + back missing + shape 1.96→1.11.
- **Windows → perception**: urllib to `http://127.0.0.1:8770` works (WSL localhost forwarding; use 127.0.0.1, `localhost` costs ~2 s). Fallback built in: `wsl.exe -e curl ...` (tested). WSL IP refused (server binds 127.0.0.1).
- **skills.py hooks**: `teach_pose` asks to step back, then stores `scene_ref` in poses.json; `pick` compares at hover before descending → `{"ok": false, "error": "object not where it was taught", "compare": ...}`; after lift sets `lift_confirmed`; `place` sets `place_confirmed`. `check_scene NAME` skill (no motion); `./skill record_scene NAME` attaches a ref to an existing pose (pick_spot/drop_spot have none yet). Server down → hooks skip with a note. `SCENE_CHECK=0` disables. Snapshots → `logs/scenes/`.
- `scene.py map [img]` → `captures/scene_map.png` + `logs/scene_map.json`: only the mat region maps sensibly; laptop/webcam/cables sit beyond the cam-4 table plane (off-plane or "far, rough").

### First real grip + why the mints box is a bad demo prop (2026-11-28 ~22:00)

- `measure_shift.sh`: GPU detector on the front cam vs the teach-time frame → box shift in mm (≈10–15 mm each re-stand) → pose `pick_now` = `pick_spot` + shift. **First successful closure on the box: `holding: true`, g 2.52** (box width), but it slipped out on the lift (grip only +0.04 past contact → now +0.15 squeeze).
- Next attempt the box was already leaning from the previous one and toppled at first touch. The 75 mm × 15 mm box is top-heavy and tips at the lightest contact — **use the 32 mm AprilCubes (printing) for the demo**; keep the box for "find/point" fallback.
- Scene memory (`scene.py`, hooks in pick/place, `./skill record_scene NAME`, `check_scene NAME`) is in; poses don't have `scene_ref` yet. `motions.py` (lv1 smooth parameterised actions, Codex) passes dry-run only.

### Live test of everything (2026-11-28 ~22:30)

- `roarm.stream_path()` (one serial session, joint targets every 80 ms, closed-loop finish) replaced per-sample move_xyz in motions.py: present 125 s → 33 s. Live OK: present, wave, point_at, hover_over, sweep (67 samples, smooth on camera), look_around (119 samples, 44 s). nudge not run.
- **First pick-and-place reported success**: `autoresearch.py --real --pose pick_spot --place drop_spot` → 1 trial, measured box shift (+5, +26) mm, open 49 mm, squeeze 0.15 → lifted, placed. Cameras afterwards: box gone from the tape mark and under the wrist cam at drop_spot, apparently lying on its side (not verified it didn't tip on release). Outcome classifier counts "left its spot" as lift — weakly separates carry vs knock; add a "held in gripper" camera check.

### LLM-in-the-seat end-to-end (2026-11-28 ~22:15)

- Real `server.py` (20 tools incl. motion_*) driven by a Sonnet subagent over HTTP (curl.exe): "find the teal box, point at it, wave, home" completed in 11 calls; one reach error recovered by itself. Box confirmed standing upright at drop_spot → the earlier autoresearch pick+place really carried and placed it.
- Fixes from its feedback: `locate(object)` skill (GPU detector on front cam + table homography → table x,y mm; live: (198,−214) vs placed at (216,−203)); `list_poses` returns xyz + has_scene_ref + workspace hint; SafetyErrors carry a plain-language `hint`; `pick` adds `held_visual` (wrist-cam teal blob ≥ 20000 px after lift — threshold untested).

### ✅ LLM plain-language pick-and-place works (2026-11-28 ~22:25)

- autoresearch carried the box drop→pick_spot (1 trial); `record_scene pick_spot` / `drop_spot` saved scene refs.
- **Sonnet in the model seat, via HTTP only**: "Pick up the teal mints box and put it on the drop spot, then go home" → list_poses → locate → check_scene (match) → pick (holding, lift_confirmed 2/2) → place (place_confirmed) → home → locate: box at (195,−214) vs drop pose (216,−203). Camera-confirmed standing at the drop spot. 8 calls.
- Cleanups: temp poses marked `internal` (hidden from LLM); list_poses notes on gripper-target vs footprint-centre and which success signal to trust; held_visual is advisory (gave false negative).

- agy Gemini model ids (2026-11-28): gemini-4-carbon-{low,medium,high}, gemini-4-neon-*, gemini-4-argon-*, gemini-4-hydrogen-*, gemini-3.8-flash-*. Use `--model gemini-4-carbon-high` for a Gemini-in-the-seat run (gemini-3.1-pro-high does not exist).

### ✅ Gemini in the driver seat (agy, Gemini 4 Neon High) — 2026-11-28 ~22:30
- "The teal mints box is on the drop spot. Put it back on the pick spot, then go home." → list_poses, locate, check_scene(drop_spot)=same, pick(drop_spot) holding+lift 3/3, place(pick_spot) confirmed, home, locate (238.5,−67.6). Camera-confirmed standing on the tape mark. 8 calls, 349 s.
- LLM-driver notes: call curl.exe with `</dev/null` (hangs waiting on stdin otherwise); pick/place block 48–80 s (raise client HTTP timeout ≥ 120 s).

### RUA SDK path + reviews (2026-11-28 ~23:40)
- `rua_adapter/` (hebbian-rua 0.1.9 wheel in rua_adapter/.venv, WSL): RoArmTools mirrors the SDK's RobotTools interface → the SDK's GeminiRobotTools drives our 17 server tools as `roarm_*`; CombinedTools can merge with an SO-101 station. curl.exe fallback added (WSL can't reach Windows 127.0.0.1). Dry-run vs the real server OK; needs GEMINI_API_KEY + GEMINI_MODEL (`run_gemini.py --list-models`).
- Codex review → 8 safety fixes (intermediate per-joint send order checking + seed_last_cmd, checked home, checked contact retreat, final-step contact check, SAG_CHECK restore, fresher torque re-enable, motions sag pre-check, roll range ±2.6). Not yet re-tested on the arm.
- Gemini review → red colour restored, agent prompt covers locate/check_scene/motions, nudge/sweep hidden from LLM, demo_plan updated (real timings, film at 1× + speed-ramp), perception starts offline when weights cached.

### Grok review fixes (2026-11-29 ~00:10)
- scene.object_moved_or_lifted now separates **lifted** (gone/rose majority) from **pushed** (moved only); pick's lift_confirmed = lifted. autoresearch success needs lift_confirmed True and not toppled; no camera check → "unverified_hold", no place. place_confirmed false if the shape changed (tipped). gripper wrapped (always returns ok); server blocks operator-only tools over HTTP and turns skill exceptions into ok:false; agent HTTP timeout 420 s; pose names sanitised; poses.json written atomically; autoresearch temp pose internal.
- New vision tools: detect(objects, camera), scan_table(). Images attached in agent.py for look/find_color/locate/detect/scan_table; RUA adapter attaches any result with image_url.
- ⚠ Re-test on the arm: real pick lift detection under the new lifted/pushed split; all Codex motion fixes.

### Hands-free setup `bootstrap.py` (2026-11-28 ~23:55) — docs/setup_new_venue.md
- `./bootstrap all` = connect → sensors → cameras → table → cam_calib → survey (+ REPORT.md); per-setup folders `setups/<ts>/`, previous live files archived in `previous_live/`; hand setup archived as `setups/2026-11-28_hand/`. roarm.PORT now from `setup_active.json`; skills/scene camera names from `cameras.json`; skills.locate fuses every calibrated camera.
- **Contact sensing (live, 9 touches at (190,40))**: in clear air the measured tip hangs ~7 mm BELOW the command (sag), so lag must be RELATIVE to the first step. Load jump (S/E/T vs first-step baseline) is the first and cleanest signal: z −117.0 ± 0.0 mm over 3 touches, +0.8 mm vs the hand plane. Winner: OR(rel. lag > 6, load > 60), 6 mm steps, 1 hit (thresholds ≥ 2.5× clear-air noise: load 23, lag 1.7 mm). Lag-only fires ~1.5 mm deeper with ~2× the press load.
- **Table by touch**: 12/12 contacts (r 165/215/255) in 12 min. Contacts are ~3 mm higher at r 215 than r 165 in EVERY direction → arm-frame cone (shoulder-zero/FK error ≈ 3–4°), not a tilted table. Plane+radial model z = ax+by+c+k·r: rms 0.73 mm (plane 1.9 mm); within ±1.3 mm of the hand plane over the work area. roarm.table_z uses it (`radial_model` in teach_points.json).
- **Camera calibration**: wrist found by roll ±0.5 (image change 22–32 vs ≤ 12); privacy cam 0 = bit-identical frames → dropped; names kept by thumbnail NCC (0.94–0.98). Tip finding: raise-diff / open-close-diff / both ("joint") / GPU "robot gripper" box. GPU box is useless (LOO 50–290 mm). Diffs work when the tip is in view but latch onto cables/people/border otherwise. Front: open/close H locates the box within 15.6 mm (LOO 14 mm) vs hand H 2.5 mm (reference came from the hand H, so biased). Side: LOO 33 mm (grazing view). Back: no valid fit. Merge rule keeps the old per-camera H when the view is unchanged and better.
- auto_pose: touch found the box top at −78.6 (box lying on its side, 35 mm) without moving it. Pick on the generated pose FAILED: jaws closed on air, box tipped flat and pushed ~25 mm (+x). Roll↔jaw mapping (gap = π/2 + b − r) and the depth-corrected centre (y −80 vs −66) unverified → needs a wrist-cam top-down alignment before trusting auto poses.

### Live re-test after reviews (2026-11-29 ~00:15)
- Codex fixes on hardware: move_xyz 0.3 mm with intermediate-pose checking seeded; guarded_descent into the mat → contact at −117.9 (lag +6.7, load +174) and a checked retreat; checked skills.home → home pose. ✅
- `motion_dance("happy")` live: 15.6 s @ 100 bpm (effective 100), 103 frames sent (~6.6 Hz, rest skipped-ahead, all pre-validated), min tip clearance 103 mm. ✅ Looks fine on camera.
- Tiered library live on the server: L0 9 tools, L1 18, L2 3 seeds (move_object, show_and_dance, inspect_table) + define/practice/promote/list.
- Bootstrap: connect/cameras/table/survey automatic; table by touch beats hand plane (0.73 mm with radial FK term); automatic homographies not better than hand → hand front H kept; auto_pose pick failed (knocked box over) → treat auto_pose as height-only.
- Box currently lying flat at ≈ (265, −95): needs re-standing before pick / move_object practice.

### Hearing + voice (2026-11-29 ~00:45)
- 4 webcam mics (WASAPI "Web Camera", 48 kHz) + JBL Flip 6 (Bluetooth, default output). Laptop mic array still records silence.
- ⚠ sounddevice: sd.rec() STOPS a running sd.play() (shared stream) → play test audio from a separate process (play_beat.py). Earlier "mics hear nothing" was this bug.
- `listen(seconds)`: loudest webcam mic, loudness, tempo (spectral-flux autocorrelation): clicks 120 → 120.5 (conf .82 on all 4 mics); drums 90 → 89.3, 140 → 140.0, 110 → 110.2. WAV attached to Gemini in agent.py (server serves audio/wav under captures/). RUA adapter attaches JPEG only.
- `say(text)`: Windows System.Speech through the speaker.
- ✅ Live: listen to a 110 bpm beat → say "I hear about 110 beats per minute" → 20-beat dance at 110.2 bpm.

### Dance fixed: endpoint/IK keyframes + measured dynamics (2026-11-29 ~01:20)
- The first dance "barely moved": validated only on paper. Measured causes: (1) every T:101 used acc 10 → base reached <50% of ±0.4 rad per 0.55 s beat; acc ≥ 60 saturates (spd ignored); (2) 20 Hz streaming of tiny steps; (3) stage pose 230 mm above table = mostly above the low-aimed cameras.
- Measured step response (acc 60): settling ≈ 0.25 s + 0.9 s/rad (0.5 rad → 0.65–0.9 s); peak speeds b 1.4–2.5, s 0.8–1.3, e 1.3–1.7, t 1.6–2.2, r 2.1–3.6 rad/s.
- Fix: `execute_keyframes` (default) sends only each keyframe endpoint with acc 60, slightly early; `fit_keys_to_dynamics` scales each segment so it is reachable in its beat (keeps tempo); stage lowered to tip z≈39 (156 mm above table). `_send_joints(acc=)` param added.
- Endpoint keyframes: custom move keys accept {"xyz":[x,y,z],"tilt":a3,"g":{"abs":..}} → IK.
- Measured reach (sampled just before each next keyframe; an earlier measurement sampled right after sending and under-reported): happy b .87 s .88 e .83 t .62 r .74; IK endpoint dance b .95 s .63 e 1.09 t .85.

### Cameras re-aimed + listen-and-dance on the new engine (2026-11-29 ~01:40)
- side (2) now looks UP at the arm (dance shots); back (3) now a high overview from behind (arm + mat + box in one frame); front (4) unchanged (still the calibrated one). Descriptions in cameras.json `_desc`. pick_spot scene_ref re-recorded; drop_spot's removed (stale); box_auto marked internal.
- ✅ Live: 100 bpm drums → heard 99.6 → say → IK-endpoint + sway/clap/bow dance at 99.6 bpm, 100% amplitude kept, measured reach b .96 s .85 e 1.07 t .69 r .98. Overhead camera shows big sweeps across the mat. `ld_demo.py` = this sequence.
- Recording 3 cams at once drops some frames (USB bandwidth) — for the video, record ≤2 cameras or lower the resolution.

### Camera localisation in the arm frame (2026-11-29 ~01:30) — `camera_locate.py`, `cameras_3d.json`
- **Auto estimate**: tip to safe spread points (move_xyz, transit at z 80 for low points, teal box keep-out: tip ≥ table+80 within 95 mm of (240,−66)); per point grab side/back/front with gripper closed vs open (g 3.10/2.30); tip pixel = centroid of the open/close difference blob, modelled as the point 30 mm behind the tip along the tool. Flicker mask (pixels changing in ≥ 30 % of points: printer LEDs, curtain), border/streak blobs rejected; model = pinhole with centred principal point + **f scan × solvePnPRansac**, then each point re-picks the blob nearest the prediction (80 px) and refits. Plain 11-DoF DLT RANSAC was useless with ~10 noisy points (nonsense K) → reported for comparison only.
- Runs `captures/camloc/run_20261129_005852` (16 pts) + `run_..._011053` (10 low/mid pts; the front cam sees nothing above z≈150), ~45 s/point (camera opens dominate). `locate()` default = AUTO_PLAN (14 pts, ~10–12 min).
- **Results (arm frame, mm)**: side **(97, −583, −10)** rms 7.0 px, 13 pts, f 1212, LOO spread 32 mm · back **(331, −399, 477)** rms 10.6 px, 15 pts, f 1074, LOO 77 mm · front **(186, 315, −11)** rms 9.6 px, 12 pts, f 860, LOO 33 mm. DLT centres agree within 9 mm (side/front) / 60 mm (back).
- Cross-check: projecting the side camera's C into the front image lands on the tripod webcam's lens (~60 px); back→front lands on the webcam behind the gripper (~70 px). `captures/camloc/crosscheck_*.jpg`.
- **Wrist camera** (`fov`): tilt +0.075 rad → 106 px → f ≈ 1410 px (HFOV ≈ 49°, not 70°). Image is rolled: a target toward +b appears image-LEFT/down (−0.94, 0.34), "below the tool" appears image-down. Stored in cameras_3d.json `_wrist`.
- **Point-at** (search over safe tips/tool angles in the base plane, joint margin 0.15 rad so closed-loop re-aims can't leave JOINT_RANGE; GPU detect "webcam"/"camera" ranked by score + expected size (80 mm at predicted distance) + centre distance — nearest-to-centre alone picked a small black gadget): first look from the auto estimate **side 8.0°, back 5.5°, front 8.8°** off-centre; after one refinement **2.1°, 3.6° (3.9° on the HTTP re-test), 2.7°**. Images `captures/camloc/point_<cam>_it*.jpg`. Residual is mostly "down" — partly the wrist camera sitting off the tool axis, so refined aims (`pointing.aim_mm`) are not pure camera-centre corrections (side aim went 70 mm lower).
- **Tools** (skills.py, live on the server): `camera_poses`, `point_at_camera(name)`, `adjust_camera_pose(name, dx_mm, dy_mm, dz_mm)` (source → llm_adjusted, keeps C_mm_auto), `locate_cameras()` (slow). server.py: camera-name enum for these, mock stubs (+ `say`) so library dry-runs work. L2 library skill **greet_cameras** (point → say hello ×3 → home) defined via define_skill (dry-run OK; not run live).
- Gotchas: don't open COM4 (./arm status) while a collect runs — the second open fails "Access denied"; run Windows Python with `-u` to see progress in logs.

### Night mode (2026-11-29 ~02:30)
- Gripper LED: `{"T":114,"led":0..255}` works — wrist-cam mean brightness 84 → 180 at 255, back to 84 at 0 (overhead cam barely changes: it lights what the gripper faces).
- Skills: `light(level)`, `light_up(object)` (locate → point_at → LED 3 s → off), `rest()` (home + LED off). `look()` auto-flashes the LED for frames darker than mean 55 and reports auto_lit. Agent prompt: always light(0) when done.

### Dark-room test (2026-11-29 ~01:35, main lights off)
- Fixed cameras see ~nothing (mean 0–0.6); LED flash doesn't help them (at home the LED points forward, away from the mat) → in the dark use the WRIST camera, which faces the same way as the LED.
- Wrist cam over the box (tip 185,−60,57, a3 2.85): LED 255 blows the box out (25 % saturated); **LED 50 = clear view** (box top + shadow + tape mark), GPU detect tight box 0.37. LED 20 looked like 255 (firmware/AE quirk — unverified). Auto-flash now uses 50 for the wrist cam, 255 for fixed cams; light_up uses 120.
- Arm at home, LED off after the test.

### Live test pass (2026-11-29 ~01:40–02:15, lights on)
| # | Test | Result | Key numbers / evidence |
|---|------|--------|------------------------|
| 1 | Health: status, LED, cams, list_poses/skills, camera_poses | ✅ | 12.16 V, torque on, home; 4/4 cams; 2 poses, 4 L2 skills (all candidate); `captures/cams/lt_health_all.jpg` |
| 2a | `pick pick_spot` (taught pose, ×3) | ❌ ×3 (box turned / toppled twice) | lifted-vs-pushed classification **correct every time**: holding false, lift_confirmed false, pushed true. `captures/cams/lt_afterpick1_cam4.jpg`, `lt_pick2_all.jpg`, `lt_pick4_all.jpg` |
| 2b | `autoresearch --real --pose pick_spot -n 3 --place drop_spot` | ✅ pick 1st trial / ⚠ place | shift (−3.3, +2.2) mm, open 49 mm, squeeze 0.15 → carried; place first raised e 1.241 (fixed, re-run) → released but box **fell flat** 56 mm from drop_spot ((179,−160)); `place_confirmed` said true = false positive (fixed). `captures/cams/lt_placed_all.jpg` |
| 2c | move back drop→pick | skipped | box lying flat |
| 3 | `move_object` + practice | skipped | box not standing at pick_spot; status still candidate (0 runs) |
| 4 | `greet_cameras` (L2) | ✅ | side ✓ (wrist cam faces side lens in `captures/rec_greet_cam2.jpg` 55–70 s), back det 2.3°, front ✓ (`rec_greet_cam4.jpg` 139 s); spoke ×3. 168 s. Side-it1/front-it0 wrist frames were BLACK → fake "0.0°" (fixed) |
| 5 | `show_and_dance happy` (L2) + `motion_dance` ik_dance.json | ✅ ✅ | happy 15.6 s @100 bpm, reach b .83 s .86 e .83 t .61 r .70, clearance 73.5 mm, 61 s total; IK: 8.0 s @90, reach b .95 s .63 e 1.09 t .85, amplitude 1.0. `captures/rec_show_dance_cam3.jpg` |
| 6 | Listen-and-dance (ld_demo + play_beat 120 drums) | ✅ | heard **120.5 bpm** (conf 0.23 — low but right), 9.96 s, amplitude .87, reach b .96 s .76 e 1.04 t .74 r .98. `captures/rec_ld_demo_cam3.jpg` |
| 7 | `light_up` + `rest` | ✅ (after fix) | 1st run point failed t 1.215 but returned ok:true; after fix pointed at (179,−160) from 110 mm, LED glow visible `captures/rec_light_up_cam3.jpg`; rest → home, LED 0 |
| 8 | Gemini 4 Carbon High (agy -p) via HTTP | ✅ | "Find the teal mints box, light it up, wave hello, then rest" → /skills, locate, light_up, motion_wave, rest: 5 calls all ok, 179 s, no coordinates invented. `logs/agy_livetest_20261129.json` (box flat, so a pick task was not given) |

**Bugs found → fixed (skills.py backup `logs/skills.py.bak_20261129_livetest`):**
- **Hover too low**: APPROACH_MM 60 left the tip ~9 mm over the 75 mm box top; open-loop first pass lands ~12 mm low → jaws pressed the box top; wrist roll at hover then turned the box 90°. → APPROACH_MM **85**; new `_hover_with_roll` rolls 20/10/0 mm above the hover (highest reachable; hover+40 needs t 1.212 > 1.2).
- Hover closed-loop re-aim can leave the joint range when carrying (drop_spot e 1.241) → accept a hover within 15 mm xy / 20 mm z instead of failing mid-place.
- **Side camera false positive**: since the re-aim, its "teal box" is the laptop screen (score 0.33–0.47 around the 0.40 threshold) → flaky check_scene/pick aborts and an 8 mm bias in locate (stale homography). `OFF_TABLE_CAMS` (cameras.json desc "not for the table") excluded from SCENE_CAMS + locate.
- Precheck at hover: the higher arm hides the box from the back cam (0.392) → "missing only, other cams agree" = occluded, not abort (`_occluded_only`).
- place_confirmed true for a box lying flat (drop_spot has no scene_ref) → `_tipped_vs_any_ref`: mask long-axis change > 45° vs a taught (non-internal) scene_ref ⇒ place_confirmed false + `tipped` evidence (offline: fallen box −80°→8° flagged; standing box not).
- light_up reported ok:true when point_at failed → retries at 100 mm, returns ok:false with the error if it still can't point.
- camera_locate.point_at: black wrist frame (USB bandwidth while 3 cams record) → detector boxed the whole frame and reported 0.0° → retry up to 3×, else "no detection" (backup `logs/camera_locate.py.bak_20261129_livetest`).
- rec_any.py: `REC_CAMS` env (scene checks need back/front free — recording them made the pick precheck see black frames → abort). New `rec_for.py TAG SECS CAMS` records while the server runs an L2 skill.

**Still open:** pick from the taught pose is unreliable with this prop — the jaws pre-open to ~49 mm around a ~46 mm-wide box (≈2 mm per side), so a few mm of xy error hits it; autoresearch (measured shift) worked first try. Release at drop_spot tips the box (drops from ~24 mm above table?) — check place height. `held_visual` gave a false positive (box on the table in view). The new hover/roll fallbacks are only live-tested on pick_spot/drop_spot. **Box needs re-standing** (now flat at ≈(179,−160)) before move_object/practice; then run practice ×3 for trust.

## Quick use (from WSL, in this folder)

```bash
./arm status              # voltage, xyz, joint angles, loads, torque state
./arm home                # {"T":100} move to init pose (only works if boot init succeeded)
./arm send '{"T":105}'    # any raw JSON command; optional 3rd arg = seconds to listen
./arm log 10              # dump serial output for N seconds
./arm snap [file.jpg]     # laptop webcam frame -> captures/
```

`./arm` runs [roarm.py](roarm.py) under **Windows** Python 3.12
(`%LOCALAPPDATA%\Programs\Python\Python312\python.exe`, has `pyserial`, `opencv-python`, `numpy`),
because the COM port and webcam are only visible to Windows.

## Connection

| Item | Value |
|---|---|
| Controller | ESP32 (MAC `EC:C9:FF:F1:3F:60`), Waveshare RoArm-M3 firmware |
| USB port | The **other** USB-C on the base → CP2102N serial `10E98346…` → **COM4** |
| Wrong port | First USB-C → CP2102N serial `FC00606F…` → COM3, silent (LiDAR passthrough?) |
| Driver | Silicon Labs CP210x 11.2.0.167, installed via Windows Update API (silabs.com 403s scripted downloads) |
| Serial | 115200 8N1, newline-terminated JSON. Keep DTR/RTS low on open; pulsing RTS resets the ESP32 |
| Wi-Fi | AP `RoArm-M3` / `12345678`, `http://192.168.4.1/js?json=<cmd>` — returns only `{"ok":1}`, no feedback. Reachable from WSL directly |
| Power | 12 V DC jack **and the power switch on the base must be ON**. USB alone powers only the ESP32 |
| WSL USB | usbipd not installed; not needed since we go via Windows Python |

## Commands verified

| JSON | Effect | Notes |
|---|---|---|
| `{"T":105}` | feedback → `{"T":1051,...}` | `x,y,z` mm; `b,s,e,t,r,g` joint rad (base, shoulder, elbow, wrist tilt, wrist roll, gripper); `tB..tG` load; `torswitchX` 1=torque on; `v` = volts×100 |
| `{"T":100}` | move to init pose | Prints `Init failed, skip moveInit.` if servos weren't powered at boot |
| `{"T":101,"joint":J,"rad":R,"spd":0,"acc":10}` | move one joint to R rad | J: 1 base, 2 shoulder, 3 elbow, 4 wrist tilt, 5 wrist roll, 6 gripper. Verified on 5 and 6 |
| RTS pulse | reboot | Boot runs servo check + homing, then mission `boot.mission` (currently empty) |

## Known states

- **Home pose** (after boot): b≈0, s≈0, e≈1.61, t≈0, r≈0, g≈3.12 rad; xyz≈(346, −3, 209) mm. Holding loads ~20–140.
- **Booted without servo power** → servo IDs 11,12,14,15,16,17 "failed", `v=0`, joints report placeholder ±π values. Fix: switch on, then reboot.

## Joint findings (camera-verified)

| Joint | Finding |
|---|---|
| 6 gripper `g` | ≈3.13 = closed; **lower = open** (2.7 ≈ slightly open, lower jaw swings down) |
| 5 wrist roll `r` | +0.4 rad rotates gripper visibly about forearm axis; 0 = level (home) |
| 3 elbow `e` | **+ = forearm down**. +0.2 → tip z −63 mm, x −11. Home 1.6 ≈ forearm level. Cmd 1.4 only reached 1.453 (limit or still settling — recheck) |
| 4 wrist tilt `t` | **+ = tip down**. ±0.3 → z ∓50 mm, x barely changes |
| 2 shoulder `s` | **+ = leans forward & down** (toward monitor!). +0.1 → x +20, z −35. −0.1 → x −18, z +27 |
| 1 base `b` | **+ = y+ = swings toward the laptop camera**; − = toward the wall. ±0.15 → y ≈ ±45 mm |

**Verified ranges (heartbeat #4, `probe_limits.py`)** → `JOINT_RANGE` in roarm.py = only what's been physically reached:
- elbow `e`: reached **1.29** (cmd 1.24) going down — stopped by the box (z > 330), not the joint. The old "≈1.41 limit" was gravity sag (+0.05) + unsettled reading. Upper verified 2.0.
- wrist `t`: **−0.77 … +1.15** free, stopped by box both ways (not the joint).
- shoulder `s` (heartbeat #5): back to **−0.854** (box x ≥ 120 stopped it, load ~55); forward to **+0.364** along an in-box path (e 1.25, t 0.75–1.0), tracking within 0.015, load ~50 — no sign of a joint limit yet. Forward beyond needs a lower floor (table teach).
- **Sag margin widened (heartbeat #6):** a pose passing the old sag check still landed at z=57 (3 mm under floor). Now `SAG` = (0, 0.03, 0.08, 0.03) **plus a 10 mm margin** on the sagged prediction; that pose is now refused.
- **Gravity sag at long reach:** at s 0.35 / e 1.25 the elbow sat +0.043 above command → tip **28 mm lower** than FK of the command (z 61 vs 89). `check_pose()` now FK-checks both the commanded pose and a sagged one (`SAG` = s +0.02, e +0.06) against LIMITS; `move_joints` uses it for every step.
- Elbow sags ≈ +0.05 rad under gravity at all angles; a stall test must look at progress over several steps, not command-vs-reached.

**What picking needs (IK, no motion):** gripper straight down (a3 = π) at x 200–300 near table height needs s +0.3…+0.8, e 1.4…2.2, t +0.4…+1.3. 45° down needs similar s. With current verified ranges + 60 mm floor the reach map (`workspace_map.py`) is just x≈300–380, z≈120–300 — **no table access until the table floor is taught and the shoulder probed forward.**

Frame (as seen from the webcam): **+x = forward = left in image, toward monitor**; +y = toward camera; +z = up. Joint readings lag the command by ~0.02–0.03 rad when read 2.5 s after `spd:0,acc:10` moves — probably still settling.

## Motion accuracy (T:104, `spd 0.25`, pitch t=0) — raw data in `logs/accuracy_T104.json`

- Where no joint is near its limit (z ≤ 160 at x 300–340): **z lands 6–8 mm low**, x within ~1 mm. Repeatable.
- Targets needing the shoulder to lean back (x 300, z ≥ 200) land 15–25 mm low, shoulder sits at ≈ −0.15. **Not a hard limit**: one closed-loop re-aim reached (302, 0, 199) with s = −0.176 → the firmware IK just under-delivers there.
- Hysteresis: same target 10 mm different approached from above vs below (z 185 vs 176 at x300 z200 target).
- Base deadband ≈ 0.02 rad (~6 mm sideways at x≈340): small y changes don't move it.
- Elbow didn't go below ≈ 1.41 when commanded 1.4 directly — possible soft limit, unconfirmed.
- **Root cause of bad re-aims (heartbeat #2, `logs/trace_T104.json`):** T:104 settles in < 1 s, so not a settle bug. For small changes the firmware IK's shoulder/elbow deltas don't get executed (shoulder stayed 0.063 across +7/+14 mm re-aims); only the wrist moves — in the pitch-keeping direction that *lowers* the tip. → **Don't use T:104 for fine positioning.**
- Direct joint commands (T:101) land within ~0.005 rad on wrist/elbow — **except the shoulder, which has ~0.035 rad backlash/sag depending on direction** (cmd 0 → 0.035, −0.1 → −0.065, +0.1 → +0.107) and the elbow sags +0.05 near 1.6 (cmd 1.6 → 1.651).
- **Fitted kinematics** (`fit_fk.py`, `logs/fk_fit.json`, 27 samples from `logs/fk_samples.json`): r = L1 sin s + L2 sin(s+e+o2) + L3 sin(s+e+t+o3) + r0, z = L1 cos s + L2 cos(…) + L3 cos(…) + z0 with L1=236.82, L2=150.11, L3=172.20, o2=−0.010, o3=0.080, r0=24.21, z0=−0.62 (mm/rad). RMS 1.4 mm, max 3.3 mm vs firmware-reported xyz. L1 matches Waveshare's published 236.82 mm.
- `move_xyz` now does step-wise motion + `correct()` closed-loop re-aim (≤3 tries, tol 3 mm, stops if not converging). Open bug: at (340,0,150) a +6.7 mm re-aim made it go *down* 6 mm — suspect `settle()` returns mid-interpolation or T:104 interpolates from its internal last goal.

### Own IK (heartbeat #3) — current motion method

- `kin.py`: FK/IK from the fitted model (round-trip exact). `a3` = absolute tool angle from vertical; IK keeps it fixed (default = current).
- `roarm.move_joints(q)`: FK-checks **every intermediate pose** against `LIMITS` and `JOINT_RANGE` *before* sending; tip step ≤ 20 mm; T:101 per joint.
- `roarm.move_xyz()` / `./arm xyz X Y Z [a3]`: IK → move_joints → closed-loop re-aim on measured xyz (tol 2 mm, ≤ 4 passes).
- Test (`logs/ik_test.json`): 5 targets incl. y = ±60 all within **0.5–1.9 mm**. (340,0,190) refused pre-move (needs elbow < 1.42 at that tool angle).
- `./arm joints B S E T` for FK-checked joint moves. Firmware T:104 path removed.

### Backlash, not sag (heartbeat #7, `logs/sag_samples.json`)

- 20 random poses, commanded vs reached: error is **direction-dependent backlash**, not pose-dependent sag. Moving "uphill" (−s / −e, against gravity) stops short: elbow +0.045, shoulder +0.03–0.045. Moving "downhill" lands within ~0.005–0.01. Wrist ±0.015.
- Fix: `move_joints` now finishes every move with a **downhill final approach** (`APPROACH` = s −0.06, e −0.08 pre-pose, FK/sag-checked; skipped if unsafe). Re-test of 8 poses: elbow ≤ 0.007, shoulder ≤ 0.01 (one 0.027 where pre-pose was skipped). ≈ 15 mm → ≈ 2–3 mm tip error before closed-loop.
- SAG margin kept as the safety backstop for when the pre-approach is skipped.

## Camera calibration (heartbeat #6) — rough

- Side webcam, affine pixel↔(x,z) fit from 6 tip poses (`logs/cam_cal.json`, images `captures/cal_P*.jpg`, contact sheet `captures/cal_grid.jpg`). ≈2 px/mm; fit error 4–32 px (≈2–16 mm) — tip located by eye, affine ignores perspective; extrapolates badly far from the tip workspace (base comes out at x≈77 instead of ~0).
- **Estimates (assume objects in the y=0 plane, depth unknown):** table z ≈ −55…−105 mm; mints box x≈245, z −55…0; pen top x≈305, z≈+48; medallion x≈220 on table.
- → Table is ~120–160 mm **below** the current 60 mm floor. Floor stays at 60 until the user's teach points confirm the table (only the user widens limits).
- Needs a second view (or hovering + base sweep) to get y of objects.

### Tip marker (heartbeat #8)

- User put white tape (with an inverted "3") on the gripper end. In `captures/tape.jpg` it sits at ≈ (292,177) px at home.
- `vision.py find_tape()` (HSV white blob, optional ROI) **fails**: the tape is grey in shadow and the monitor wallpaper behind it (city lights) is equally bright/unsaturated → picks wallpaper even in a 100 px ROI. Fix options: dark/plain wallpaper or monitor off behind the arm, or a saturated coloured marker (green/pink/blue), or frame-differencing while wiggling wrist roll.

## Table (hand-taught 2026-11-25 19:42) — `logs/teach_points.json`

- 8 points, plane flat within **2.6 mm**. Table z ≈ **−129 at the base, −115 at x=250, −106 at x=400** (rises 3.2° away from base in arm frame — base slightly tilted or shoulder zero ~3° off; doesn't matter, floor follows the plane).
- `check_target` floor = **table plane + 25 mm** (`FLOOR_MARGIN_MM`), replacing the flat 60 mm floor. x ≤ 400 / z ≤ 330 unchanged.
- First teach attempt crashed (feedback read timed out right after torque-off; crash skipped torque re-enable, leaving the arm limp). Fixed: retrying `_query`, and teach/`./arm torque on` only re-enable torque after setting goals = current pose (refuse if no feedback).

## Torque off = FAST FALL, not a safe stop (2026-11-25, `captures/fold_sheet.jpg`)

- `{"T":210,"cmd":0}` releases all joints. From home the **upper arm swings backward (toward the right side / where the user sits / laptop) at speed**, then the forearm flips over and lies on top: final s ≈ −1.6, e ≈ 3.03, tip ≈ (77, −1, 58). No serial feedback for ~4.4 s during the fall.
- It ends neatly "folded", but the swing sweeps the area behind/right of the base quickly. **Never use torque-off as an E-stop or trigger it without the user's OK and the area behind the arm clear.** Teach mode requires the user to hold the forearm first.
- Recovery: `./arm torque on` (holds folded pose), then `./arm home` (firmware T:100) — the folded pose is outside JOINT_RANGE/box so `move_joints` won't plan from it.

## Screen keep-out (hand-taught 2026-11-25) — ACTIVE

- 6 points, flat within 4.1 mm. Screen runs **diagonally** across the arm's front-left: from ≈ (491, −61) to (105, −495), z 88–306; leans back ~12° from vertical. Normal toward arm = (−0.751, 0.629, −0.200).
- `check_target`: tip must be ≥ `SCREEN_MARGIN_MM` (50) on the arm's side of this plane (replaces blanket x ≤ 400); sag check adds 10 mm. The plane is treated as infinite (conservative beyond the monitor's edges).
- Distances: home 134 mm (user's eyeball: ~15 cm ✓), mints top 181 mm, (450,0,200) 57 mm.

## First mints approach (2026-11-25, with user)

- Mints box ≈ 35 (along x) × 15 (along y) × 75 mm tall, centre ≈ (245, −125), top ≈ z −45 (user: tip at z +20 was ~65 mm above it; from y=0 hover, box was 125 mm toward the wall).
- Gripper is a "crocodile": tape jaw fixed, other jaw swings. Pointing down at b=−0.47: **wrist roll r = −0.47 puts the jaw gap camera↔wall (across the 15 mm thickness); r = +0.47 across the 35 mm width** (`captures/roll_cmp.jpg`). g = 2.3 opens ≈ 4–5 cm.
- Descent stopped at z = 0: z −10 needs shoulder 0.362 > verified 0.36; grasp height (~−70) needs s ≈ 0.45–0.5 → probe shoulder forward in a clear area first.
- ⚠ `./arm home` (firmware T:100) is **not FK-checked**; it ran after a refused lift from z=0 over the box. It rose away safely, but in future: only home after the arm is confirmed at a safe height.

## Laptop keep-out (hand-taught 2026-11-25) — ACTIVE

- 4 points (front edge corners at table height y≈176–227, lid top corners y≈378–434 z≈124–131), flat within 2.2 mm, sloped plane (50°). Tip kept ≥ 50 mm on arm side. Any taught entry other than `table` is now a keep-out plane (`KEEPOUTS` in roarm.py; edge-only teaches fall back to a vertical plane through the edge).

## Shoulder forward probe 2 (camera side, b = 0.6, z = −40, tool pointing down)

- Tracks to **s = 0.629** (cmd 0.608), load 51 → 75 — no limit found. `JOINT_RANGE['s']` → (−0.85, 0.62).
- Leaning forward, gravity makes the shoulder **overshoot by ≈ +0.02** (got > cmd) → tip 7–21 mm **low**. Downhill approach doesn't fix this direction; `move_xyz` closed loop does. Within SAG margin (s +0.03). Log `logs/probe_shoulder_fwd2.json`.

## First pick attempt — mints box (2026-11-25, FAILED, `captures/pick_sheet.jpg`)

- User photos (from behind the base, facing the screen) showed: box's 35 mm face is **parallel to the screen**; at roll +0.47 / b −0.5 the jaw gap also ran **parallel to the screen** (along the box's 35 mm length), fixed jaw just past one short end.
- Ran: open g 1.9 → descend (255,−140) to z −60 (−70 refused: sagged pose within margin of floor), no load jump on the way down → close in 0.08 steps; jaw stalled at g ≈ 2.50 (lag 0.12, loadG −300) → lift.
- **Result: jaws caught only the top corner (~15 mm down); closing pushed the box, it toppled when lifted** and now lies on its side by the medallion. No damage.
- Lessons: (1) need to grip **deeper** (≥ 30–40 mm down a 75 mm box) → the floor margin + sag margin block z < −60 here; allow a dedicated, slower "grasp mode" with a smaller sag margin over a known object, or approach with the tool tilted. (2) **Centre the box between the jaws** — with a crocodile gripper the fixed jaw should be ~2–3 mm off one face, the moving jaw clears the other. (3) A load spike during closing ≠ a grip; confirm by checking the box moves with the lift (camera) before trusting it. (4) The gripper stalls at g ≈ 2.5 on a 35 mm object → rough g↔width: 1.9 ≈ ≥ 45 mm, 2.5 ≈ 35 mm, 3.13 = closed.

## Second pick attempt (2026-11-25, FAILED, `captures/p2_sheet.jpg`)

- Box re-stood at ≈ (238, −15), 15 mm face toward the webcam. Empirical wrist roll: at b −0.06, **r = +0.06 → jaws face-on to webcam (gap along y); r = −1.5 → gap along x**, fixed jaw on the base (−x) side, moving jaw opens toward +x. (My "gap angle = b + r" model was wrong — orientation must be checked on camera.)
- Webcam alignment at z = 0 looked good (fixed jaw ≈ 5 mm outside the near face). New **`grasp_mode()`** (user-approved: floor = table + 10 mm, no sag margin, scoped to the final descent only) let it reach z = −75.
- **Box toppled during the descent** (z −55…−70: wrist load jumped 31–54, below my 90 "contact" threshold), so the gripper closed on air (g → 3.09, no stall).
- Lessons: (1) **contact threshold must be ~20–25 for light objects** near their top, or better: camera check every 5 mm once the jaws are within ~15 mm of the object's top; (2) give the fixed jaw ≥ 10 mm clearance from the face, not ~5; (3) ~5 mm of x error ≈ the whole margin — need a top-down or second view (phone/wrist camera) for reliable alignment.
- `grasp_mode` restores normal margins on exit (verified 25 / 10 after use).

## Gripper opening vs g (2026-11-25, `captures/gw_sheet.jpg`)

- Measured at home with wrist roll 1.5 (opening plane faces the webcam), ≈2 px/mm: tip-to-tip **3.1 ≈ 0, 2.8 ≈ 27, 2.5 ≈ 47, 2.2 ≈ 59, 1.9 ≈ 76, 1.6 ≈ 90 mm**. Commanded g reached within ~0.02. → `GRIP_TABLE` / `g_for_width()` in roarm.py.
- At home with roll 0 the jaws open mostly toward the webcam (hard to see).

## Projective camera model (DLT) — `fit_dlt.py`, `logs/cam_dlt.json` (2026-11-25 ~21:15)

- 12 tip poses spread in x/y/z, tape tip **hand-labelled** (auto tape detection was right on only ~3/12: medallion, wall and other gripper parts fooled it). 3×4 DLT fit: **reprojection rms 3.3 px**.
- Independent checks: fitted **camera centre (236, 378, 134)** = right at the taught laptop lid (y 378–434, z 124–131) ✓; ray–table-plane intersection of the box's bottom-front edge gave a **74 mm** long edge for the 75 mm box ✓.
- Use: pixel on the table → ray ∩ taught table plane → full (x, y). Calibration points only reached v ≤ 550; objects near the image bottom (v ≈ 710) are extrapolated (and near the lens edge) → expect more error there. Add low calibration points near the table to improve.
- The arm's reported tip xyz **is the taped fixed-jaw tip** (DLT built on tape pixels fits at 3 px).

### DLT refit with low points (2026-11-25 ~21:55) — `fit_dlt3.py` → `logs/cam_dlt.json` (current)

- +6 hand-labelled tip points at z −30…−60 (image v 585–705, the band where table objects appear); one more (L2) looked mislabelled (41 px) and was dropped. **18 points, rms 5.7 px**; camera centre **(233, 431, 132)** — sits on the taught laptop lid (y 378–434, z 124–131) even better than the first fit.
- Table points at the image bottom are still the least certain (lens distortion not modelled; a few low points 8–11 px off).
- Flat mints box now: front-bottom edge (281,−38)→(203,−19), ≈ 80 mm (real 75), rotated ≈ −14° → centre ≈ (242, −46), top z ≈ −100. Medallion ≈ (106, −267), pen stand ≈ (154, −313).
- Scheduling note: z ≤ −50 near x ≈ 150–200 is mostly infeasible under the normal floor + sag margins; low calibration needs grasp-mode style margins.

## Pick attempts 3–5 (2026-11-25 ~21:20–21:50, user away, authorised) — all closed on air, box never moved

- Box (lying) localised by DLT: x 213–287, bottom-front edge y ≈ −20. Webcam "green-box extent" check (left/right/bottom px of the green colour) worked well as a no-contact sensor — image-difference ROIs gave false alarms from the gripper's own body/shadow.
- **Root cause: the box is lying FLAT (75 × 35 footprint, 15 mm tall, top ≈ z −100)**, not on its edge — the "35 mm" face was actually top face + front edge seen obliquely from the high webcam. Jaws stopped at z −90 (sag check refuses lower even in grasp mode), i.e. 10 mm **above** the box → closed on air in all three attempts.
- Jaw orientation (pointing down, b ≈ 0): **roll 0 → gap along y (camera↔wall)**, fixed jaw on the camera side; **roll −1.5 → gap along x**, moving jaw opens toward +x. (Attempts 3/4 orientation was right; height was the problem.)
- Exiting a grasp needs `grasp_mode()` too (the path starts below the normal floor).
- **A flat 15 mm box cannot be gripped within the current limits** (needs tips ≤ ~table + 8 mm). Needs the user to stand it up, or to approve a lower grasp floor / a sag check that trusts the closed-loop measured tip in grasp mode.

## Workspace (2026-11-25)

- Laptop webcam viewing from the side. Arm on right of frame, forearm at home points **left toward a monitor**; from the camera the gripper overlaps the screen, so user measured **≈15 cm gap from gripper tip (home, x≈346) to the screen**, but the screen is angled against the wall so the gap varies sideways. **Keep x ≤ ~400 mm until a proper limit is set; shoulder + is the risky joint.**
- Pen, mints and medallion are clear of the gripper's straight-down path.
- Test objects on table in front of base: pen (now standing without its holder, left of mints), box of mints (upright), medallion (flat).
- Plan: dedicated camera for the arm later (user charging a spare phone meanwhile).

## Log

- 2026-11-25 — First connection. Installed CP210x driver, found correct port (COM4), turned on power switch, rebooted via RTS → homed OK at 12.15 V. Installed Windows Python + helper. Laptop webcam (Intel LNL AVStream) works as camera 0.
- 2026-11-25 — Scene set up with webcam side view. Tested gripper (open 2.7 / close 3.1) and wrist roll (±0.4) — directions confirmed on camera. Returned to home.
- 2026-11-25 — Tested all 4 reach joints with small moves (±0.1–0.3 rad), directions recorded above. Returned to home each time.
- 2026-11-25 — Heartbeat #1: measured T:104 accuracy on safe grid; added closed-loop `correct()` to move_xyz. One non-convergence case open.
- 2026-11-25 — Heartbeat #2: traced T:104 (firmware IK is the problem, not settling); swept 27 joint poses and fitted FK (1.4 mm rms). Safety slip: sweep's last pose reached z=21 mm (< 60 mm floor) because joint moves bypass LIMITS; nothing touched; rule tightened.
- 2026-11-25 — Heartbeat #3: own IK + FK-checked joint motion; ≤ 2 mm on all reachable test targets; pre-move check confirmed refusing the z=21 pose.
- 2026-11-25 — Heartbeat #4: workspace map + joint probes; elbow/wrist ranges wider than thought; JOINT_RANGE set to verified values; shoulder range + table floor now gate picking.
- 2026-11-25 — Heartbeat #5: shoulder range −0.854…+0.364 verified; found 28 mm gravity sag at long reach → sag-aware pre-check. JOINT_RANGE s widened to (−0.85, 0.36). IK regression 0.3 mm.
- 2026-11-25 — Heartbeat #6: rough camera calibration; table/object position estimates; second small floor overshoot (z=57) → sag check widened + 10 mm margin.
- 2026-11-25 — Heartbeat #7: identified joint error as direction-dependent backlash; downhill final approach cuts elbow error 0.05 → 0.007 rad.
- 2026-11-25 — Heartbeat #8: no motion (user about to hand-teach). Tape detector written; white-on-city-wallpaper not separable yet.
- 2026-11-25 — Table taught (8 pts, 2.6 mm flat); floor = table+25 mm. Teach crash fixed. Observed torque-off fold = fast backward fall; safety note added.
- 2026-11-25 — Screen taught (6 pts): diagonal plane keep-out replaces x≤400; straight-ahead reach grows ~50 mm.
- 2026-11-25 — Laptop taught (4 pts) → generic keep-out planes. Shoulder verified to 0.629 on the camera side; range widened to 0.62.
- 2026-11-25 — First pick attempt on mints: toppled the box (gripped only top corner). Lessons recorded.
- 2026-11-25 — Second pick attempt toppled the box during descent (contact load 31–54 < threshold 90). Lessons recorded.
- 2026-11-25 20:45 — Gripper opening map (g → mm). User away until ~01:00 SGT; loop authorised to keep retrying picks.
- 2026-11-25 ~21:50 — DLT camera model (3.3 px). Pick attempts 3–5 closed on air: box is lying flat (15 mm tall), below reachable grasp depth. Jaw orientation vs roll now confirmed.
- 2026-11-25 ~21:55 — DLT refit with low points: 5.7 px rms over 18 pts. Loop stopped: flat box (15 mm) is below reachable grasp depth; needs user (stand it up or approve lower grasp floor).
