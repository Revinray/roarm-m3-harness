# Dance / choreography (`dance.py`)

Joint-space keyframe engine. A move is a list of `(beat, {joint: delta | {"abs": v}}, ease)` relative to
the **stage pose** `b0 s-0.1 e1.85 t0.35 r0 g3.1` (tip ≈ (290, 0, 111) mm, ~230 mm above the table).
Every move starts and ends on the stage pose, so moves chain. Frames are interpolated at 20 Hz with
`cos` / `minjerk` / `snap` (staccato) / `linear` easing.

**Moves** (`amp` 0–1, `beats`): bow, sway, nod, spin, clap, wave, look_around, robot_pop, shimmy, finale,
bounce, plus `custom` (`"keys": [[beat, {"b": 0.2, "g": {"abs": 2.5}}, "cos"], ...]`).
**Presets**: happy (100 bpm, 15.6 s), robot (90, 21.3 s), chill (72, 30.0 s), celebrate (120, 17.0 s).

Spec: `{"bpm": 100, "moves": [{"move": "sway", "beats": 4, "amp": 0.6}, ...], "stage": {...optional}}`.

## Safety (all checked before anything moves)
- dance box: b ±1.2, s −0.4…0.3, e 1.3…2.2, t −0.8…1.2, r ±2.6, g 1.55…3.14
- `roarm.check_pose` on every frame (FK limits + gravity sag), `check_roll`, tip ≥ 60 mm above table
- per-joint send-order intermediates (same search as `roarm._send_joints`) for every frame jump of 1…6
  frames, i.e. every skip-ahead the executor can make
- velocity caps rad/s: b 1.5, s/e 1.0, t/r/g 2.5. Too fast → tempo scaled down (`effective_bpm`);
  below 40 bpm → refused. Duration ≤ 120 s.

## Executor (`--real`, Windows Python only)
One serial session: `move_joints` to stage, then frames on a `time.monotonic` schedule — b,s,e,t via
`roarm._send_joints` (re-checks intermediates), roll/gripper as T:101 joint 5/6 when changed. Late →
skip ahead (≤ 6 frames, then the timeline slips). `_send_joints` paces 30 ms/joint, so the real send rate
is ~8 Hz; the 20 Hz plan just picks the frame due now. Health (voltage/load/torque) every 0.5 s; any
SafetyError, 3 missed feedbacks or Ctrl-C → `hold_here` at the measured pose and stop. Ends with
`move_joints` back to stage.

```sh
python3 dance.py --dry-run                 # all presets: frames, duration, effective bpm, vmax, clearance
python3 dance.py --dry-run spec.json --plot out.png   # plot needs matplotlib (else skipped)
python3 dance.py --sim happy               # real executor code against a fake serial port (no I/O)
python.exe dance.py --real happy           # MOVES THE ARM
```

LLM tool: `dance.ACTIONS["dance"] = (dance, DANCE_SCHEMA, doc)`; `dance(spec, dry_run=False)` returns a
JSON-able dict with `ok`, summary stats, and execution or refusal details. Not yet wired into server.py.
