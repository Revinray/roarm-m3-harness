# Gemini harness for the RoArm-M3 (server.py + agent.py)

The LLM only chooses **high-level skills** from `skills.py` (`list_poses`, `goto`, `pick`, `place`, `gripper`,
`look`, `find_color`, `status`, `home`) and **predefined pose names**. It never sees coordinates. All motion
safety (FK checks, limits, hover approach, grasp detection) stays in `skills.py` / `roarm.py`.

```
 Gemini  <->  agent.py (any laptop, even a Mac)  --HTTP-->  server.py (Windows box, COM4 + webcams)  ->  skills.py
```

## 1. Start the server (on the Windows box)
```
PY=/mnt/c/Users/<you>/AppData/Local/Programs/Python/Python312/python.exe   # from WSL; or just `python` in PowerShell
$PY server.py                 # REAL arm, 127.0.0.1:8765
$PY server.py --lan           # REAL arm, reachable from other laptops (0.0.0.0:8765)
$PY server.py --mock          # fake skills + placeholder images, no hardware (or ROARM_MOCK=1)
```
- `GET /skills`: tool list with JSON-schema params generated from `skills.py`. Pose names are an `enum`
  from `poses.json`, so the model cannot invent them. `save_pose` is marked `operator: true` and the agent hides it.
- `POST /call` `{"skill": "pick", "args": {"name": "pick_spot"}}`: the skill's JSON result (always has `ok`).
  Arguments are checked first (unknown skill, extra or missing args, values not in the enum all return `ok: false`).
- `GET /image?path=...`: serves images under `captures/` only. Results that include a `path` also get an `image_url`.
- One lock serialises every call (single serial port). Every call is appended to `logs/server_calls.jsonl`.
- Note: from WSL, `curl localhost:8765` may not reach a Windows-side server. Use `curl.exe`, or run the agent with Windows Python.

## 2. Run the agent
```
pip install google-genai                       # only dependency (already in the Windows Python)
export GEMINI_API_KEY=...                      # or GOOGLE_API_KEY
export GEMINI_MODEL=gemini-3.8-flash           # default; set to whatever model id the hackathon hands out
python agent.py --list-models                  # check which ids your key can actually use
python agent.py "pick up the teal box from pick_spot and put it on drop_spot" --server http://WINBOX_IP:8765
python agent.py "..." --mock                   # local mock skills, no server needed
python agent.py "..." --dry-run [--server ...] # print tool schema + system prompt + a scripted plan, no Gemini call
```
- With `--dry-run`, the plan is **executed only if the backend is a mock**. Against real hardware it is only printed.
- From WSL, pass env vars to Windows Python with `WSLENV=GEMINI_API_KEY:GEMINI_MODEL`.
- Loop: Gemini function calling with automatic calling disabled, at most 25 tool calls per task (`--max-calls`).
  After `look` or `find_color` the image goes into the next turn, so the model can see. If `pick` returns
  `holding:false`, the harness adds a note and the system prompt tells the model to retry once, then home.
- `ROARM_MOCK_PICK_FAILS=N` (on the mock server) makes the first N picks miss, to test the retry path.
- Ctrl-C stops the loop between skills. A skill that is already running finishes its motion.

## 3. Teach / add poses
Move the arm to the spot (for example torque off and move it by hand, or `./arm` commands), then:
```
$PY skills.py save_pose pick_spot "table spot where test objects are put"
$PY skills.py list_poses
```
For pick/place poses, save the grasp height (jaws around the object). `pick`/`place` add a 60 mm hover above it.
Restart is not needed: `/skills` re-reads `poses.json`, but start a new agent run so it sees the new enum.
Good starter set: `pick_spot`, `drop_spot`, `camera_view` (wrist cam sees the table), `above_table`.

## 4. Mapping onto RUA / ORA later
- `server.py`'s `/skills` + `/call` is the **driver surface**: a named-skill API with JSON results. It is a
  different layer from RUA's joint-level `Plant` driver. It sits *above* motion control, like RUA's "routines/actions".
- RUA route: a small adapter exposes each `/skills` entry as a RUA tool or action (HTTP passthrough), so a RUA-side
  Gemini loop (`hebbian_rua/client/llm/gemini.py`) can call `pick`/`place` on the RoArm next to the SO-101.
  The camera images (`/image`) can go into `observe()` style payloads.
- ORA route: wrap `/call` as an ORA tool (or as a code-mode function `pick(name)`). No CellAdapter is needed,
  because we are not exposing joint control.
- Either way, keep the rule: the model gets named poses and skills, never raw coordinates.
