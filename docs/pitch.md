# Pitch: RoArm-M3 x Gemini

**We turn an LLM's one-off improvisations into verified, repeatable robot skills.**

Gemini acts only through tiered tools: L0 primitives, L1 skills and L2 tasks. In our runs it took positions from
perception tools and taught poses instead of inventing them, and every motion passes safety checks it cannot
turn off. Ordinary non-LLM code scores every outcome with cameras and sensors. Sequences that keep succeeding get promoted (`define_skill` -> `practice` -> *trusted* after 3 successes at 80% or better,
demoted after 2 failures in a row). Low-level parameters such as grasp offset, wrist direction and table and
camera calibration tune themselves from the same scores.

Think of it as an **autoresearch harness for LLMs**. The idea comes from Sam's
[samyooole/autoresearch-bots](https://github.com/samyooole/autoresearch-bots): the LLM is the teacher, not part
of the control loop. It proposes. Fixed code executes, measures and keeps what works.

Hardware: a Waveshare RoArm-M3 (cheap 5-DoF arm with a "crocodile" gripper), USB webcams and a Bluetooth speaker.
Gemini drives it through the Hebbian RUA SDK. Technical details are in [approach.md](approach.md), and the full
lab log is in [../NOTES.md](../NOTES.md).

---

## The harness finds better methods

Most of the progress in this project came from the same loop: try a method, score it with sensors, and keep the
better one. Six real examples from our log:

| Problem | First method (tried) | What the score showed | Method we kept | Result |
|---|---|---|---|---|
| **Where is the table?** | Estimate it from camera pictures | Rough. Depth from one camera is poorly constrained | Press down gently and detect contact from position lag or a load jump, then fit a plane | **0.53-0.55 mm rms** plane fit (home and venue) |
| **Camera calibration** | Find the gripper tip by image differencing | In the busy venue, people walking behind the table fooled it. Methods disagreed by up to **300 px** | The gripper carries a printed ArUco cube to known spots, and every camera reads the tags | **0.86 mm rms** across 2 cameras |
| **Hearing music** | Record from the mics while playing a test beat | The mics looked deaf. Recording was stopping playback | Pre-create the audio, play it in a separate process, record at the same time | Heard **110, 100 and 120 BPM** correctly, then danced to it |
| **Holding a cube** | Square grip across two faces | The crocodile jaw wedges the cube out | Diagonal corner grip, firmer squeeze, rubber bands on the jaws | Cube holds much better through the lift |
| **Picking** | One camera to find the cube | One camera is blind along its line of sight | Two-camera alignment plus self-healing retries that remember the offset that worked | 6 first-try picks in a row in one direct test session; across today's logged server calls **5 of 10 picks lifted**, 3 of them via self-healing retries |
| **Dancing** | Stream small joint steps on the beat | "It barely moved": joints reached less than half the planned swing | Measure servo dynamics (**0.25 s + 0.9 s/rad** to settle), send IK endpoint keyframes slightly early | **83-96%** measured reach on the main joints |

The pattern is the point. None of these fixes came from a datasheet. Each came from a measured failure, a new
candidate method, and a score that decided between them. The same loop runs on a smaller scale inside the
skills: a missed pick is classified (missed, pushed, slipped, toppled), one parameter changes, and the working
value is written to `logs/grasp_offset.json`.

**What learns today, and what does not.** The skill library and the parameters learn. Motor control at control
rate is fixed, hand-written code (our own fitted IK, guarded descents, safety checks). A learned fast policy is
the next level (see Roadmap).

## It sets itself up at a new venue in about 20 minutes

No tape measure and no hand-measured calibration (an operator only hands the arm the calibration cube). This happened at the hackathon venue today:

1. **Connect.** Find the serial port, check 12 V, enable torque without a jump.
2. **Table by touch.** Guarded touch probes find the table plane (0.55 mm rms at the venue).
3. **Cameras.** The gripper carries the ArUco cube to known spots, and both cameras calibrate from it
   (0.86 mm rms fit residual, in-sample). In use, the two cameras agree on a resting cube's position within roughly 7-20 mm.

`./bootstrap all` runs these steps and archives the previous setup, so the venue setup can be repeated and
rolled back.

## Gemini in the seat

- **On the twin (mock server):** Gemini 4 Carbon, through the Hebbian RUA SDK, completed the full cube task end
  to end.
- **On the real arm:** when `pick_cube` failed, Gemini adapted by itself. It re-located the cube, looked through
  the wrist camera, read the sensors and composed its own approach from L0 primitives (roll, open, move_to). It
  never invented a coordinate. We have not yet recorded a full end-to-end Gemini cube task via the RUA SDK on the real arm.
- **Earlier real-arm runs (2026-11-28):** LLM-driven pick-and-place of a box from a plain-language instruction,
  including one run driven by Gemini 4 Neon. See the results table in the [README](../README.md).

Task success today = pick lifted + place executed; placement accuracy is reported separately (often 20-40 mm off, and `placed_ok` can be false while the task passes). Tightening that gate is next.

Picking status, honestly: **the first autonomous picks work, and reliability is improving through
self-healing.** The crocodile jaw is the main limit.

## The twin: a model of the arm corrected by its sensors (partly built / next)

Every skill call has an expected outcome and an observed one. The difference (the residual) tells us which part
of the model is wrong: kinematics, sag, servo timing, table plane, camera map or gripper geometry.

- **Built:** the fitted kinematics, the measured servo timing, the table and camera calibrations, and a mock
  server that Gemini can plan against.
- **Next:** each skill result reports `expected / observed / residual`. Small residuals update parameters
  automatically. Large ones trigger the matching recalibration step, or ask Gemini to investigate.
- **The goal:** Gemini plans in the twin, only passing plans run for real, and the real results correct the
  twin.

We keep the twin to geometry, timing and loads. Contact physics (how a 30 g cube slides under a jaw) is where
simulation and reality diverge, so the real arm stays the judge.

## Roadmap: from logged attempts to a fast learned policy (next step, not done)

Every attempt is already logged and scored: `logs/trials.jsonl` (pick trials with observation, action and
outcome label) and `logs/server_calls.jsonl` (every tool call the LLM made). That is exactly the training data
for **lv3**: a small, fast learned policy (wrist-camera crop plus joint state, run in ONNX inside the skill layer)
that the LLM-written programs teach. The LLM stays the teacher. It never becomes the controller.

| Level | Status |
|---|---|
| lv1: LLM-callable, parameterised smooth actions (wave, point, dance) | Built and run on the arm |
| lv2: self-healing trials scored by fixed code, skill promotion | Retries and the fall-down ladder ran on the arm. **`find_cameras` promoted to trusted (3/3, 15:48):** Gemini via RUA tried the tools, defined the skill and practised it; a pass means every step completed (aim reached, line spoken), not that the camera was seen. `move_cube` was earlier promoted at 14:52 by a gate that ignored placement; rescored it is 2/5 (lift 5/5, placed within 30 mm 2/5), so it was put back to candidate and the gate now requires placement |
| lv3: learned policy trained from the logged trials | Next step. Data is being collected now |

---

## Suggested 60-second video

Record at 1x and speed-ramp the slow parts. Record no more than 2 cameras at once (USB bandwidth drops frames).
Add a terminal overlay showing Gemini's tool calls.

| Time | Shot | On-screen text / voice-over |
|---|---|---|
| 0:00-0:05 | Arm at home, wide shot of the venue table | "An LLM improvises. We make what works repeatable." |
| 0:05-0:13 | Venue self-calibration: guarded touches on the table (sped up), then the gripper setting the ArUco cube on spots | "New venue, no tape measure. It finds the table by touch and calibrates its cameras with a cube it carries. About 20 minutes." |
| 0:13-0:20 | Split screen: front and back camera views with the cube detected in both | "Two cameras find the cube and agree within about 8 mm." |
| 0:20-0:32 | Terminal overlay of Gemini's tool calls (`find_cubes`, `pick_cube`, ...) over the arm footage | "Gemini acts only through tools. When a pick fails, it looks again and adapts." |
| 0:32-0:40 | Self-healing re-grasp: a miss, a re-locate, then a successful lift | "Fixed code scores every attempt and remembers the offset that worked." |
| 0:40-0:48 | Beat plays on the speaker, `listen` reports the BPM, the arm dances | "It hears the tempo and dances to it, using its own measured servo timing." |
| 0:48-0:53 | Lights down, gripper LED lights up the cube | "Night light: it lights what it looks at." |
| 0:53-1:00 | Close; dance bloopers | Do not show *trusted*: no skill has passed the corrected gate yet |

Only show shots we actually record. If the skill-promotion moment is not captured live, show the
`practice` / `list_skills` output from a real run rather than a mock-up.
