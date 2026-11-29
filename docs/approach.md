# Approach: a robot that sets itself up, checks itself, and teaches itself

The question behind this project: can Gemini drive a cheap 5-DoF arm (Waveshare RoArm-M3) at a venue it
has never seen, without anyone giving it coordinates, calibrating it by hand, or writing low-level motion
code? We split the work into three layers. Each layer turns what the arm does into something the layer
above can rely on.

```
 Gemini (planner)   - picks tools, reads results, adapts        RUA SDK  GeminiRobotTools
      |  tools: L2 tasks > L1 skills > L0 primitives
 Skill layer        - safe motion, perception, memory           server.py  skills.py  macros.py
      |  every call: expected vs observed
 Model of the arm   - kinematics, table, cameras, gripper,      kin.py  roarm.py  cubes.py
                      timing; corrected from sensor residuals    bootstrap.py  cube_wand.py
```

## 1. Self-setup at a new venue

A robot that needs a person with a tape measure at every venue is not autonomous. `./bootstrap` measures
the venue itself:

| Step | What it measures | How |
|---|---|---|
| connect | serial port, supply voltage | probe every CP210x port, read feedback |
| table | the table plane | 12 guarded touches. Contact = position lag > 6 mm or a load jump > 100. Plane plus radial-term fit: rms 0.53 mm at home, 0.55 mm at the venue |
| cameras | which camera is which | snapshot every index |
| camera calibration | pixel to table x,y | **held-cube wand** (below) |

**Held-cube camera calibration (new at the venue).** At home, the tip was found in each camera image by
looking for pixels that changed between frames. In a busy hackathon room, people walk behind the table,
so the tip-finding methods disagreed by up to 300 px. We switched to a target the robot carries itself:
the gripper holds a printed ArUco cube and sets it down at 10 known spots. Both cameras read the cube's
tags at each spot. One tag offset shared by both cameras plus one homography per camera fit with
**0.86 mm rms** (in-sample fit residual, not independently validated). In use, the front and back cameras agree on a resting cube's position within roughly 7-20 mm.
People moving in the background do not affect it, because tag detection ignores them.

## 2. A model of the arm, corrected by its sensors (the "twin")

The arm is a black box: no datasheet for sag, backlash, or how its crocodile gripper moves. Following
standard engineering practice, we keep a model of what each sensor should read, compare it with what it
does read, and use the difference (the residual) to correct the model.

| Model piece | Prediction | Sensor that checks it | Example correction |
|---|---|---|---|
| Kinematics (fitted FK/IK) | tip x,y,z | joint feedback, closed-loop re-aim | within 2 mm after correction |
| Sag under load | tip droops several mm | final z vs target | sag margin, downhill final approach |
| Servo timing | settle in 0.25 s + 0.9 s/rad | sampled reach ratio | dance keyframes sent early |
| Table plane | contact height | load / position-lag spike | re-probe when residual > 3 mm |
| Cameras | cube pixel to x,y | two cameras must agree | recalibrate when they disagree |
| Gripper | jaw path when opened | descent stops early (contact) | **measured today: the moving jaw dips ~26 mm at 55 mm open** |

Every failure we hit today was an unflagged prediction error:
- **Stale camera map:** about 45 mm off after the cameras were moved.
- **Moving jaw:** it swings down below the tip as it opens.
- **Wrist camera:** it looks about 100 mm ahead of the jaws.

A residual check would have caught each one on the first touch. That is the next step: each skill result
carries `expected / observed / residual`. Small residuals update parameters automatically. Large ones
trigger the matching recalibration step, or ask Gemini to investigate.

**Where the LLM sits.**
1. *In the twin, planning first.* Gemini tries a plan against the model (the mock server is its first
   version), and only plans that pass run on the real arm.
2. *On the real arm, the twin as critic.* Gemini acts on the real arm while the twin watches and flags
   surprises.

We want both: plan in the twin, execute for real, and feed residuals back. We keep the twin to geometry,
timing and loads, not contact physics. Simulating how a 30 g cube slides under a crocodile jaw is exactly
where simulation and reality diverge.

## 3. Tools at three levels, and promoting what works

Gemini sees about 46 tools in three levels (`docs/skill_levels.md`):
- **L2 tasks:** `move_object`, `show_and_dance`, `greet_cameras`, `inspect_table`.
- **L1 skills:** `find_cubes`, `pick_cube`, `place_cube`, `locate`, `look`, `listen`, `say`, `light_up`,
  and motions such as `wave` and `dance`.
- **L0 primitives:** `move_to`, `move_joints`, `set_gripper`, `set_roll`, `read_sensors`.

Gemini can `define_skill` a new sequence and `practice` it. After 3 successes at 80% or better it is
promoted to *trusted*; 2 failures in a row demote it. Repeatable behaviour moves up a level. Today's live
run showed why the low levels matter: when `pick_cube` failed twice, Gemini looked through the wrist
camera, read the sensors, re-located the cube, and composed its own approach from L0 primitives (roll,
open, move_to). It never invented a coordinate.

## 4. Autoresearch levels (Sam's framing, `samyooole/autoresearch-bots`)

| Level | Idea | In this repo |
|---|---|---|
| **lv1: code agent writes actions** | An LLM writes smooth, parameterised action programs instead of joint-by-joint commands | `motions.py` (point_at, hover_over, wave, present, look_around); `dance.py` (IK keyframes from endpoints, fitted to the measured servo timing, with measured reach) |
| **lv2: self-healing researcher** | Run a trial, score it with a fixed scorer, adjust parameters, repeat | `autoresearch.py` (grasp trials scored success / missed / pushed / slipped / toppled from camera evidence); `cubepick.pick_cube` retries: after a miss it re-finds the cube, tries the next offset, and remembers the one that worked (`logs/grasp_offset.json`) |
| **lv3: learned policy** | LLM-written programs are the *teacher*; the best ones generate data for a fast camera policy (ONNX) that runs at control rate | Sam's spike does this in MuJoCo for an SO-101: one frozen scorer number per episode. In his tests the LLM program beat the hand-written one on a hard case. For the RoArm, the plant would be our twin, the teacher Gemini writing pick programs, and the scorer a camera-confirmed lift |

The key design rule from Sam's spike, which we follow: **the LLM is not in the control loop.** It proposes
programs and plans. Fixed, non-LLM code executes and scores them. That keeps the robot safe and the scores
honest.

## 5. Safety that does not depend on the LLM

Every motion passes checks that the model cannot turn off:
- **Joint and roll ranges.**
- **Table floor.** The taught plane plus a margin, with a reduced grasp margin only during the final
  descent.
- **Keep-out radius** around the base.
- **Intermediate-pose checks** for each joint's send order.
- **Load and voltage abort.** This fired today, when a jaw pressed into the table (load 518 > 400) and
  when the 12 V plug came loose.
- **Guarded descents** that stop on contact and back off.

Operator-only tools (save_pose, teach_pose) are blocked over HTTP.

## Status (2026-11-29, venue)

| | |
|---|---|
| Venue setup (table probes, held-cube camera calibration) | ✅ 0.55 mm table plane; cameras 0.86 mm fit residual, ~7-20 mm two-camera agreement |
| Cube finding (2 cameras fused) | ✅ cameras agree within ~8 mm |
| Gemini 4 Carbon via the Hebbian RUA SDK | ✅ full task on the twin (mock); adapts on the real arm |
| Cube pick on the real arm | ⚠️ first autonomous picks working (6 in a row in one direct test session; 5/10 lifted across today's logged server calls, often via retries); later misses when the cube's rotation changed, addressed with a yaw-aligned wrist roll whose direction is learned. Reliability improving via self-healing retries; the crocodile jaw (wedges the cube out, dips when opened) is the main limit |
| Not learned yet | Control-rate motor control is fixed code; the skill library and parameters learn. lv3 learned policy is future work |
| Skill promotion on the real arm | ✅ `find_cameras`: composed by Gemini via RUA, practised 3/3, auto-promoted 15:48 (pass = every step completed; camera detection not checked). ⚠️ The earlier 14:52 promotion of `move_cube` used a gate that ignored placement. Rescored: 5/5 lifted, 2/5 placed within 30 mm. Put back to candidate; the gate now requires `placed_ok` |
| Next | Visual servo for grasping (jaw and cube in the same camera image), residual checks in every skill result |
