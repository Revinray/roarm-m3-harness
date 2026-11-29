# Heartbeat — autonomous improvement loop for the RoArm-M3

Each wake-up does ONE small, verifiable improvement, records it, and schedules the next.
The user asked for this (2026-11-25) so work continues without waiting on them.

## Every iteration

1. Read `NOTES.md` (state) and the **Backlog** below; pick the top unchecked item (or a sub-step of it).
2. Pre-flight: `./arm status` (if it prints `Init failed`, the controller booted without servo power → RTS reboot homes it) — require V ≥ 11.0, torque on, no load > 400. If not, stop moving, log, and report.
3. `python.exe snapall.py <tag>` (cams 1 wrist, 2–4 room; cam 0 = laptop, off) and look at the views before any move: arm visible, nobody's hand/body near the arm, scene as expected. If a person is near the arm or the scene changed unexpectedly → no motion this tick.
4. Do the step. Prefer measurement/code over motion. Motion only via `./arm xyz|rel|joints` / `move_xyz` / `move_joints` (all FK-checked pre-move). No raw T:101/T:104 sends except gripper/roll.
5. Verify with status + camera. Return to home (`./arm home`) when done moving.
6. Record: findings → `NOTES.md` (tables/log line); code → `roarm.py`; tick off/add backlog items here.
7. Schedule next wake-up. Report to the user only when something notable happened or a decision needs them.

## Hard safety rules (never relax inside the loop)

- **Setup 2 (2026-11-28):** arm moved, old geometry archived. Until the user re-teaches the table: flat floor z ≥ 60, x ≤ 400 (defaults). **Never bypass `check_target`/`check_pose`.** Only the user may widen limits (incl. accepting a camera-estimated table floor); the loop may tighten them.
- User OK'd (2026-11-25) **touching and picking up the test items** (pen, mints, medallion). Do it slowly: approach from ≥ 40 mm above, descend in ≤ 10 mm steps, close gripper gradually and stop when gripper load rises; lift ≤ 50 mm; put items back down where they were. Nothing heavier/fragile beyond those items.
- If `logs/TEACH_ACTIVE` exists the user is hand-guiding the arm: **no serial commands at all** this tick.
- No firmware flashing, no Wi-Fi/config changes, no boot-mission edits, no installing system software.
- Any unexpected collision, stall, voltage drop, or the arm ending somewhere other than commanded by > 25 mm → stop motion, home if safe, log, tell the user.
- **Every joint-space move must be FK-predicted (logs/fk_fit.json) inside `LIMITS` before it is sent** — single-joint moves are not exempt (heartbeat #2 slip: a sweep reached z=21 mm).
- **Never send torque-off (T:210 cmd 0) from the loop.** It makes the arm fall backward fast. Only `./arm teach` with the user holding, or on the user's explicit request.
- If the arm is found folded (s < −1.2): `./arm torque on` then `./arm home`, only when the camera shows nobody near the arm.
- Keep moves slow (`spd` ≤ 0.25 for T:104) and small (≤ 20 mm steps).

## Backlog (top = next) — SETUP 2, fast loop authorised by user 2026-11-28 ("figure out best way")

- [ ] **Wrist cam (cam 1) geometry:** point the gripper down at a safe height; find what cam 1 sees, image orientation vs arm x/y, where the jaws/tip sit in its image. Sweep base to find the mints box in cam 1.
- [ ] **External cams 2–4 DLT:** tip poses spread in 3D (z ≥ 60), detect tape in each view (auto + hand-check), fit P per camera, check consistency.
- [ ] **Triangulate the mints box** (corners/bottom) from ≥ 2 cameras → box pose + **table height estimate** → propose floor to user (do not apply).
- [ ] **Wrist-cam visual servo:** centre box under jaws using cam 1 at a hover height; measure achievable alignment accuracy.
- [ ] Pick (needs user-taught table floor): v3 rules + wrist-cam checks.

Setup-1 history: own IK (≤ 2 mm), backlash approach, sag checks, joint ranges, grip table, grasp_mode, DLT method, 5 failed picks (see NOTES).
