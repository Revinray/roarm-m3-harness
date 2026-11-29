# Tool levels and the self-extending skill library (`macros.py`)

Each tool description starts with its tag, and `GET /skills` gives each tool a `level` field. The model is told to use the highest level that fits.

| Level | Tag | Tools |
|---|---|---|
| L2 | `[L2 task]` | Saved, parameterised sequences in the library: `move_object`, `show_and_dance`, `inspect_table`, plus anything the model defines |
| L1 | `[L1 skill]` | `skills.SKILLS` (pick, place, goto, home, locate, scan_table, check_scene, ...), `motion_*` (incl. `motion_dance`), library L1 skills |
| L0 | `[L0 primitive]` | `move_to(x,y,z,tilt_rad?)`, `move_joints(b,s,e,t)`, `set_gripper(width_mm or g)`, `set_roll(rad)`, `wait(s)`, `read_sensors()`, plus vision `look`, `detect`, `find_color` |
| none | `[meta]` | `list_skills(level?)`, `define_skill(...)`, `promote_skill(name)`, `practice(name, args)` |

L0 motion goes through roarm's checked paths. `check_target`, IK and `check_pose` (including the sagged pose) run first, then
`roarm.move_xyz` / `move_joints` re-check every intermediate step. The roll is limited by `check_roll`, the gripper is clamped to 1.6-3.13, and a health check runs before each move. In `--mock`
the same checks run against motions' I/O-free `_DryRoarm`.

## define_skill
```json
{"name": "point_at_object", "description": "Locate an object and point at it", "level": 2,
 "params": {"object": {"type": "string", "description": "what"}, "height": {"type": "number", "default": 80}},
 "steps": [{"tool": "locate", "args": {"object": "{object}"}, "save_as": "loc", "expect": {"found": true}},
           {"tool": "motion_point_at", "args": {"x": "{loc.table_xy_mm[0]}", "y": "{loc.table_xy_mm[1]}", "height": "{height}"}}],
 "example_args": {"object": "teal mints box"}}
```
- Templates: `"{p}"` takes a param or an earlier `save_as` result, with `.key` / `[i]` access. A string that is only a template keeps the value's type.
- Step options: `if_ok_false`: `"stop"` (the default) or `"continue"`. `expect`: `{field: value}` (a mismatch counts as ok:false; for example, `pick` must report `holding: true`).
- Refused, with reasons, when: the name is unsafe or taken (use `replace: true` to overwrite), a tool is unknown, operator-only, meta, or not at a strictly lower level (L1 may use only L0; L2 may use L0 and L1),
  an arg is unknown, a template variable is undeclared or used before it is set, a default has the wrong type, or the **dry-run fails**. The dry-run runs in a sandbox `Dispatcher`: mock skills
  with the real pose and camera names, motions' dry-run planners (dance gets `dry_run=True`), and L0 on a fresh `_DryRoarm`. Real safety math applies throughout.
  Required params with no default need `example_args`.

## Execution and records
- A library tool runs every step through `Dispatcher.call`, so validation, operator gating, safety and logging apply to each step.
  The dispatcher RLock is held for the whole sequence. The call returns `steps` (per-step results), `final`, and `error` naming the failed step, plus `path`/`image_url` from the last image step.
- Every real run is recorded (`practice` runs the same path and is logged as practice). A candidate becomes trusted after 3 successes at 80% or better
  since its last status change. A trusted skill is demoted to candidate after 2 consecutive failures. `promote_skill` moves a trusted L1 skill to L2, and is refused if an L2 skill uses it.
- Results carry `tools_changed` when the tool list changed. agent.py and `RoArmTools` then re-read `/skills`.
- Storage: `skill_library.json` (real), `logs/skill_library_mock.json` (`--mock`), or `ROARM_SKILL_LIBRARY`. Writes are atomic, with per-skill
  history (capped at 100 entries). Seeds are written when the file is first created. Dry-run calls go to `logs/skill_dryrun_calls.jsonl`.

## Clients
- `GET /skills?min_level=1` hides L0, `?max_level=1` hides L2, `?meta=0` hides the meta tools. Operator tools stay flagged `operator`.
- `python agent.py --mock --dry-run [--min-level 1]` prints the tools grouped by level. `RoArmTools.from_server(url, min_level=1)`.
- Fixed along the way: in `--mock`, `motion_dance` used to get `dry_run=False` (on Windows that would open the COM port), and
  `_validate` crashed on its anyOf schema.
