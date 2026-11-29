# RoArm-M3 + Gemini 1-Minute Demo Plan (Hebbian x DeepMind Hackathon)

## 1. 1-Minute Video Storyboard (60 s)

- **0:00–0:08 — Hook & architecture:** Wide shot of table + terminal overlay. Voiceover: "Gemini drives our Waveshare RoArm-M3 through high-level named skills only — zero raw coordinates, all motion safety in the skill layer, bridged cleanly next to Hebbian RUA."
- **0:08–0:16 — Natural-language prompt:** Show the command live:
  > `"Check the table from camera_view, confirm the teal foam block is at pick_spot, pick it up and place it on drop_spot, then wave hello and return home."`
- **0:16–0:26 — Visual inspection:** Gemini calls `list_poses` → `goto("camera_view")` → `find_color("teal", "wrist")` (or `look("wrist")`). Split-screen shows the wrist-cam image attached to the tool response and Gemini's 1-line narration confirming the block.
- **0:26–0:44 — Pick & place:** Gemini calls `pick("pick_spot")` (60 mm hover → open → closed-loop descent → stall-checked grasp → lift, `holding=true`), then `place("drop_spot")` (hover → descend → open → lift).
- **0:44–0:54 — Verification & flourish:** Gemini calls `look("front")` to visually verify the block landed on `drop_spot`, optionally `goto("wave_hi")` + `gripper("open")`, then `home()`.
- **0:54–1:00 — Close:** Terminal prints Gemini's one-line summary; card with GitHub repo + stack (RUA SDK + Gemini + RoArm skill bridge).

## 2. Predefined Poses to Teach (`skills.py save_pose <name> "<desc>"`)

| Pose name | Description to save | Teaching notes |
|---|---|---|
| `camera_view` | `Wrist cam angled down to inspect pick_spot and drop_spot` | High z (~60 mm), tool angle `a3 ≈ 2.9`; full table in frame. |
| `above_table` | `Safe high hover over the center of the workspace` | Clearance waypoint; clear of props. |
| `pick_spot` | `Grasp pose centered on the prop at the left tape mark` | Save at **grasp height** (~15–20 mm above table; jaws straddling prop). `pick` adds 60 mm hover. |
| `drop_spot` | `Release pose at the right tape mark` | Save at release height (~20 mm above table), 10–15 cm right of `pick_spot`. |
| `point_left` | `Point above pick_spot without touching it` | Fallback pose (~50 mm above `pick_spot`). |
| `point_right` | `Point above drop_spot without touching it` | Fallback pose (~50 mm above `drop_spot`). |
| `wave_hi` | `Arm raised high to wave hello to the camera` | High, clear of table/laptops; pair with `gripper("open"/"close")`. |

## 3. Best Props for the Crocodile Gripper

- **Geometry:** **3–5 cm tall, ~3 cm wide**, flat base (stable against the swinging lower jaw), slightly compressible or **grippy** surface (EVA foam cube, magic-eraser block, silicone/rubber block, or light cardboard cube wrapped in matte teal/green/yellow masking or gaffer tape).
- **Avoid:** Flat items (<20 mm tall — jaws hit floor margin before grasping) and tall/narrow slick tins (topple when the moving jaw contacts one side).
- **Contrast:** Saturated matte color (`teal`, `green`, `yellow`, `red`) on a plain neutral table/mat helps both HSV `find_color` and Gemini's vision. Mark `pick_spot` and `drop_spot` lightly with tape.

## 4. Venue Pre-Flight Checklist

1. **Clear safety zones:** Leave space **behind/right of base** clear (torque-off is a fast backward fall!) and clear front/sides of laptops/monitors. Keep hand near 12 V switch on first move.
2. **Power BEFORE USB:** Plug 12 V DC and flip the **base power switch ON** before connecting USB-C. If `T:100` logs `Init failed` (`v=0`), flip switch ON and RTS-reboot.
3. **Verify USB-C & COM port:** Use the CP2102N port with serial `10E98346…` (usually **COM4**; `FC00606F…`/COM3 is silent). Run `./arm status` → confirm `~12 V`, `torque: true`, sane home joints.
4. **Verify cameras by index:** Re-check USB indices (`CAMERA_NAMES` in `skills.py`: `wrist`, `side`, `back`, `front`) since Windows DSHOW indices shift across replugs; strain-relief the wrist cable.
5. **Teach table & poses:** If table height changed, re-probe table floor; teach all 7 poses above via `skills.py save_pose`, confirm with `skills.py list_poses`, and test each pose once at low clutter.
6. **`--mock` rehearsal first:** Run `server.py --mock` + `agent.py --mock --dry-run`, verify `GEMINI_API_KEY` and `GEMINI_MODEL` (`agent.py --list-models`), then run 1 real-Gemini call against `--mock` (plus `ROARM_MOCK_PICK_FAILS=1` to confirm retry-then-home) before starting live `server.py`.

## 5. Fallback Plan If Picking Fails

If venue lighting/surface causes `pick` to miss twice (agent auto-homes), pivot immediately to zero-grasp demos that still prove Gemini vision + tool calling + reliable hardware control:

1. **Visual find & point ("Where's the teal block?"):** Place prop at either left or right mark. Prompt: *"Look from camera_view, decide whether the teal block is on the left or right spot, point to it with point_left or point_right, then return home."*
2. **Judge-driven look & inspect:** Ask a judge to put any object on the table; Gemini calls `look("wrist")` + `look("front")`, describes what it sees, and reacts physically (`goto("wave_hi")` if it sees the target color, else `goto("above_table")` and open/close jaws twice).
3. **Interactive gesture choreography:** Natural-language commands like *"Greet the judges, inspect the table from wrist and front cameras, report what is there, and park at home"* — 100% reliable, zero grasp risk, strong live-stage polish.

## Update 2026-11-28 night (after Gemini review)
- Poses that exist: `pick_spot`, `drop_spot` only. `camera_view` / `wave_hi` were never taught — use `locate` and `motion_wave` instead.
- Real timings: pick 50–80 s, place ~45 s, wave ~30 s, home ~8 s → film at 1× and speed-ramp to 60 s.
- Make the reasoning visible: put the cube/box somewhere new, then prompt *"Find the teal cube, pick it up and put it on the drop spot, then wave."* — Gemini must call `locate` / `look` to decide.
- If the object isn't where `pick_spot` was taught, run the self-healing pick: `python autoresearch.py --real --pose pick_spot --place drop_spot` (Windows Python).
