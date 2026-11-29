# Autonomy levels: what each level is and which files implement it
(These are not the same as the L0/L1/L2 tool tiers the LLM sees. Those are in docs/skill_levels.md.)

| Level | What it does | Files |
|---|---|---|
| 1 | Parameterised smooth actions. Every path is safety-checked in full before the arm moves. | `motions.py` (`ACTIONS`), and `server.py` exposes each one as a `motion_<name>` tool |
| 2 | Self-healing pick loop. It watches each failure, names the cause and changes one parameter. | `autoresearch.py`, which writes `logs/trials.jsonl` |
| 3 | Small learned policy for the final approach (not built yet). | to be trained from `logs/trials.jsonl` and wrist-cam crops |

## Level 1: motions
- `python motions.py --dry-run [action] ['{"x":230,"y":40}']` plans and validates a path with no robot I/O.
- `python server.py --mock` serves every skill plus `motion_point_at`, `motion_hover_over`, `motion_nudge`, `motion_sweep`,
  `motion_wave`, `motion_look_around` and `motion_present`. The tool schemas come from `motions.ACTIONS`. In mock mode the
  motions run on motions' dry-run backend: the safety math is real, and the result carries `dry_run`/`mock`.

## Level 2: auto-researcher (Samuel's idea)
Each trial runs this loop: observe, propose, pick, classify, update, log.
- **Observe:** run the `measure_shift.sh` logic through the perception server. The front cam's bbox bottom-centre is mapped
  to the table with the cam-4 homography and compared with the teach-time frame (or the pose's `scene_ref`).
- **Propose:** grasp = taught pose + measured shift + learned xy correction. The other parameters are `dz`, wrist-roll
  delta, opening `open_g` and `squeeze` (which sets `skills.SQUEEZE_RAD`).
- **Pick:** `skills.pick` on a temporary pose. The temporary pose is removed afterwards.
- **Classify and update:** one explainable rule per outcome:
  - missed: go 5 mm deeper; once at the depth limit, search a small xy spiral.
  - pushed: open about 8 mm wider and shift 4 mm along the push.
  - slipped: squeeze harder and go 5 mm deeper.
  - blocked: raise 5 mm and open wider.
  - toppled: stop and wait for a human to reset the object.
  - success: stop.
- Every trial is appended to `logs/trials.jsonl` with its params, command, before/after observations, pick result, outcome
  and the rule applied.

Commands:
```
python autoresearch.py --mock [--seed 6] [-n 8]          # simulated box + camera bias, prints the trial table
python autoresearch.py --real --pose pick_spot -n 5      # Windows Python + perception server: MOVES THE ARM
python autoresearch.py --real --pose pick_spot --place drop_spot
```

## Level 3: learned final-approach policy (next step)
- **Data:** each `trials.jsonl` row has the observation (shift, yaw, images), the action (params/command) and the label
  (outcome). Add wrist-cam crops taken at the hover pose (`skills.look("wrist")`, cropped around the object).
- **Model:** a tiny CNN or MLP. Input: a 96x96 wrist crop plus the proprio state. Output: the residual
  `(dx, dy, dz, droll, open_g)` and P(success). Train it offline on the success rows, plus the failure rows relabelled
  with the level-2 correction, then export it to ONNX (a few hundred kB).
- **Runtime:** `onnxruntime` runs inside the skill layer at 20-30 Hz while the arm descends. It re-aims every few mm
  from the wrist camera instead of trusting one open-loop shot.
- **What it would buy:** a closed-loop final approach with no LLM in the loop. Gemini stays the planner (it picks what to
  grab and where), but there is no second-scale LLM latency per correction, so small, light objects can be grasped
  before they are pushed over.
- **Safety stays the same:** the policy outputs only bounded deltas, and every pose still goes through `roarm`'s checks.
