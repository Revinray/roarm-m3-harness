# Parameterised motions

`motions.py` turns high-level action choices into smooth Cartesian samples below
the LLM control rate. Every sample is checked by `roarm.check_target`, `kin.ik`,
and `roarm.check_joints` before the first move. Execution stops with the failing
sample if `roarm.SafetyError` occurs.

Actions return JSON-able dictionaries with `ok` and planning/execution details:

- `point_at(x, y, height=60)` — point down above a table coordinate.
- `hover_over(x, y, height)` — hover at a table-relative height.
- `nudge(x, y, dx, dy, height_above_table=15)` — approach behind, push, lift.
- `sweep(x0, y0, x1, y1, height_above_table)` — low straight sweep and lift.
- `wave(times=2, amplitude_rad=0.3)` — safe base/wrist wiggle.
- `look_around(radius=200, z=57, n=8)` — wrist-camera poses on the safe forward arc.
- `present(height=200)` — hold the gripper high toward the cameras.

`ACTIONS` maps each name to `(function, JSON parameter schema, one-line doc)`.

Dry-run never opens serial ports or cameras:

```sh
python motions.py --dry-run
python motions.py --dry-run nudge '{"x":220,"y":0,"dx":30,"dy":10}'
```

Each dry-run line reports sample count, radial reach range, joint ranges, and the
exact refused sample on failure. Normal use imports `motions` and calls a
function from `ACTIONS`; importing the module itself performs no robot I/O.
