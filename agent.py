"""Gemini function-calling harness for the RoArm-M3 skill layer.

The model only picks high-level skills (goto/pick/place/look/...) over PREDEFINED pose names; no coordinates.

    python agent.py "pick up the teal box from pick_spot and put it on drop_spot" --server http://WINBOX:8765
    python agent.py "..." --mock          # local mock skills, no hardware
    python agent.py "..." --dry-run       # print tool schema + a simulated plan, no Gemini call
    python agent.py --list-models         # which model ids your key can use

Env: GEMINI_API_KEY (or GOOGLE_API_KEY), GEMINI_MODEL (default below), ROARM_SERVER (default for --server).
Server mode needs only `pip install google-genai` (works on a Mac). Local mode imports server.py/skills.py and
must run under the Windows Python that owns the COM port.
"""
import argparse, json, mimetypes, os, sys, time, urllib.error, urllib.parse, urllib.request

DEFAULT_MODEL = "gemini-3.8-flash"   # current id in google-genai 3.6.x docs; override with GEMINI_MODEL / --model
MAX_TOOL_CALLS = 25
AGENT_HIDDEN = {"save_pose"}         # operator-only skills never offered to the model
READ_ONLY = {"say", "listen", "status", "list_poses", "look", "find_color", "locate", "check_scene", "cameras", "detect", "scan_table", "find_cubes",
             "read_sensors", "list_skills", "define_skill", "promote_skill", "wait"}   # define/promote only dry-run
VISION = {"look", "find_color", "locate", "detect", "scan_table", "find_cubes"}
REFRESH_ON = {"define_skill", "promote_skill"}   # (and any result with tools_changed) -> re-read the tool list

SYSTEM_PROMPT = """You control a REAL Waveshare RoArm-M3 robot arm on a table, through tools at three levels.
Tool levels (each description starts with its tag):
- [L2 task]: saved multi-step tasks (e.g. move_object, show_and_dance, inspect_table). One call runs the whole sequence
  and returns per-step results; it stops at the first failed step.
- [L1 skill]: single robust skills (pick, place, goto, home, locate, scan_table, motion_*).
- [L0 primitive]: raw but safety-checked moves and sensors (move_to, move_joints, set_gripper, set_roll, wait,
  read_sensors) plus the vision primitives look / detect / find_color.
- ALWAYS prefer the HIGHEST level that fits the request; drop to a lower level only when no higher tool does the job
  or a higher one failed and you need finer control. Prefer "trusted" library tools over "candidate" ones.
- [meta] list_skills shows every level with status and success stats. When you had to chain lower-level calls to do
  something reusable, save it with define_skill (params with "{param}" templates; earlier results via save_as, e.g.
  "{loc.table_xy_mm[0]}"; level 2 may use L0+L1, level 1 only L0). It is dry-run before saving and starts as
  "candidate"; after 3 successful runs it becomes "trusted". Use practice(name, args) only when the user gives you
  free time. Never define a skill for a one-off action.
Rules:
- Call ONE skill per turn and wait for its result (and camera image) before choosing the next action.
- Positions are predefined. Call list_poses first and only use exact pose names it returns. Never invent coordinates
  or pose names; if no poses exist or a needed spot has no pose, stop and say which pose an operator must teach.
- Use goto only for viewing, waypoint, or gesture poses (e.g. camera_view, above_table). NEVER call goto on a pick
  pose before pick (closed jaws would hit the object). pick and place already handle hover, gripper, descent, and lift.
- Always look (look or find_color) before picking: move to a viewing pose for camera='wrist', or use a fixed camera
  ('front', 'side', 'back'). Camera images are attached directly to look/find_color responses -- inspect the image
  yourself even if find_color reports visible=false (lighting can fool HSV). If one camera fails, try another once.
- After pick, check `holding`. Never call place unless pick returned holding=true. If holding=false, retry pick at
  most once (optionally look first). If it misses twice, stop, call home, and report.
- If any skill returns ok=false, read the error and adapt once; never repeat the exact same failing call.
- When finished or abandoning the task, call home, then end with a one-line summary of what was achieved.
- Keep the user informed: before each tool call write ONE short line saying what you are doing and why.
- Light: the room may be dark. light(level) sets the gripper LED (it lights what the gripper faces); look() flashes it automatically for dark frames. Always light(0) when done; rest() parks the arm with the LED off.
- Voice: say(text) speaks through the speaker — greet people and narrate key steps in one short sentence.
- Marker cubes: three printed 32 mm cubes A, B, C. find_cubes() gives their x,y; pick_cube('A') grips one wherever it is;
  place_cube(x=..., y=...) sets it down, place_cube(on='B') stacks it. Prefer these over pick/place for cubes.
- Hearing: listen(seconds) records the room (audio attached: follow spoken instructions you hear) and estimates music tempo_bpm — for 'dance to the music', pass that bpm into a motion_dance spec.
- Vision: scan_table() lists what is on the table (with table x,y); detect(objects, camera) finds any named objects; look(camera) returns a picture you can see. To find one object, call locate(object): it returns the object's table x,y (mm) from the GPU detector. check_scene(name) tells you whether the object is still where a pose was taught. Use look(camera) to see for yourself.
- motion_point_at / motion_hover_over take x,y in mm: only use coordinates that came from locate() or list_poses, never invented ones. motion_wave / motion_present / motion_look_around are safe gestures.
- pick/place take 50-80 s each; that is normal. After pick, trust holding + lift_confirmed (held_visual is advisory).
"""


# ------------------------------------------------------------------ backends
class HttpBackend:
    def __init__(self, url):
        self.url = url.rstrip("/")
        self.refresh()

    def refresh(self):
        info = self._get("/skills")
        self.mock, self.schemas = info.get("mock", False), info["skills"]

    def _get(self, path, raw=False):
        with urllib.request.urlopen(self.url + path, timeout=30) as r:
            data = r.read()
            return (data, r.headers.get("Content-Type", "")) if raw else json.loads(data)

    def call(self, skill, args):
        req = urllib.request.Request(self.url + "/call", data=json.dumps({"skill": skill, "args": args}).encode(),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=420) as r:
                return json.loads(r.read())
        except urllib.error.HTTPError as e:
            try: return json.loads(e.read())
            except Exception: return {"ok": False, "error": f"server HTTP {e.code}: {e.reason}"}
        except Exception as e:
            return {"ok": False, "error": f"server call failed: {e}"}

    def image(self, res):
        if not res.get("image_url"): return None
        try: return self._get(res["image_url"], raw=True)
        except Exception as e:
            print(f"   (could not fetch image: {e})"); return None


class LocalBackend:
    def __init__(self, mock):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import server
        self.disp = server.Dispatcher(server.load_backend(mock),
                                      log_path=os.path.join(server.LOGS, "agent_local_calls.jsonl"))
        self.mock, self.schemas, self._server = mock, self.disp.schemas, server

    def call(self, skill, args):
        return self.disp.call(skill, args, client="agent-local")

    def refresh(self):
        self.disp.refresh(); self.schemas = self.disp.schemas

    def image(self, res):
        rel = self._server._rel_capture(res.get("path"))
        if not rel: return None
        full = os.path.join(self._server.CAPTURES, rel)
        try:
            with open(full, "rb") as f:
                return f.read(), mimetypes.guess_type(full)[0] or "image/jpeg"
        except Exception as e:
            print(f"   (could not read image: {e})"); return None


# ------------------------------------------------------------------ Gemini loop
MIN_LEVEL = 0      # --min-level 1 hides L0 primitives from the model

def offered(schemas):
    """Tools shown to the model: no operator-only tools, and no levels below MIN_LEVEL (meta tools always kept)."""
    return [s for s in schemas if s["name"] not in AGENT_HIDDEN and not s.get("operator")
            and (s.get("level") is None or s["level"] >= MIN_LEVEL)]

def gemini_tools(schemas):
    from google.genai import types
    decls = [types.FunctionDeclaration(name=s["name"], description=s["description"],
                                       parameters_json_schema=s["parameters"])
             for s in offered(schemas)]
    return [types.Tool(function_declarations=decls)]


def generate(client, model, contents, config, tries=3):
    for i in range(tries):
        try:
            return client.models.generate_content(model=model, contents=contents, config=config)
        except Exception as e:
            msg = str(e)
            if i + 1 == tries or not any(t in msg for t in ("429", "500", "503", "UNAVAILABLE", "RESOURCE_EXHAUSTED")):
                raise
            print(f"   (Gemini error, retrying in {2 ** (i + 1)}s: {msg[:120]})"); time.sleep(2 ** (i + 1))


def run(task, backend, model, max_calls=MAX_TOOL_CALLS, verbose=False):
    from google import genai
    from google.genai import types
    key = os.environ.get("GEMINI_API_KEY") or os.environ.get("GOOGLE_API_KEY")
    if not key: sys.exit("Set GEMINI_API_KEY (or GOOGLE_API_KEY), or use --dry-run.")
    client = genai.Client(api_key=key)
    config = types.GenerateContentConfig(
        system_instruction=SYSTEM_PROMPT, tools=gemini_tools(backend.schemas), temperature=0.2,
        automatic_function_calling=types.AutomaticFunctionCallingConfig(disable=True))
    contents = [types.Content(role="user", parts=[types.Part.from_text(text=task)])]
    calls = refused = pick_misses = 0
    had_budget_hit = overtime_home = False
    last_fail = None
    print(f"[agent] model={model} mock={backend.mock} task: {task}")
    while True:
        resp = generate(client, model, contents, config)
        cand = resp.candidates[0] if resp.candidates else None
        if cand is None or cand.content is None:
            print(f"[agent] empty response (finish_reason={getattr(cand, 'finish_reason', None)})"); return False
        contents.append(cand.content)                 # keep as-is: preserves Gemini thought signatures
        visible_text = [p.text.strip() for p in cand.content.parts or [] if p.text and not p.thought]
        for t in visible_text: print(f"[gemini] {t}")
        fcs = [p.function_call for p in cand.content.parts or [] if p.function_call]
        if not fcs:
            fr_str = str(getattr(cand, "finish_reason", "") or "")
            if any(k in fr_str.upper() for k in ("MALFORMED", "SAFETY", "PROHIBITED", "RECITATION", "BLOCKLIST")) or not visible_text:
                print(f"[agent] abnormal stop after {calls} tool calls (finish_reason={fr_str or 'none'})"); return False
            if had_budget_hit:
                print(f"[agent] stopped after {calls} tool calls (tool-call budget exhausted)"); return False
            print(f"[agent] done after {calls} tool calls"); return True
        parts, budget_hit, ran_any, halt_reason = [], False, False, None
        for fc in fcs:
            args = dict(fc.args or {})
            fr_parts = None
            if halt_reason:
                res = {"ok": False, "skipped": True, "error": halt_reason}
                print(f"[tool --] {fc.name}({json.dumps(args)}) -> {short(res, verbose)}")
            elif ran_any and fc.name not in READ_ONLY:
                res = {"ok": False, "skipped": True,
                       "error": "skipped: call one robot action per turn and inspect prior results/images first"}
                print(f"[tool --] {fc.name}({json.dumps(args)}) -> {short(res, verbose)}")
            elif calls >= max_calls and not (fc.name == "home" and not overtime_home):
                res = {"ok": False, "error": f"tool-call budget ({max_calls}) exhausted; call home if needed or stop and summarise"}
                budget_hit = had_budget_hit = True
                print(f"[tool --] {fc.name}({json.dumps(args)}) -> {short(res, verbose)}")
            elif fc.name in AGENT_HIDDEN:
                res = {"ok": False, "error": f"{fc.name} is operator-only"}
                print(f"[tool --] {fc.name}({json.dumps(args)}) -> {short(res, verbose)}")
            else:
                if calls >= max_calls: overtime_home = True
                calls += 1
                print(f"[tool {calls:2d}] {fc.name}({json.dumps(args)})", flush=True)
                res = backend.call(fc.name, args)
                ran_any = True
                notes = []
                if fc.name == "list_poses" and res.get("ok") and not res.get("poses"):
                    notes.append("No poses are taught yet. Stop and tell an operator which poses to teach with save_pose.")
                if fc.name == "pick" and res.get("ok"):
                    if res.get("holding") is False:
                        pick_misses += 1
                        if pick_misses == 1:
                            notes.append("holding is false (attempt 1/2): grasp missed. Optionally look again, then retry pick once.")
                        else:
                            notes.append(f"holding is false (attempt {pick_misses}/2): grasp missed twice. Do NOT retry pick; call home and report.")
                        halt_reason = "skipped because pick returned holding=false; check grasp before continuing"
                    else:
                        pick_misses = 0
                elif fc.name == "place" and res.get("ok"):
                    pick_misses = 0
                if res.get("tools_changed") or (fc.name in REFRESH_ON and res.get("ok")):
                    backend.refresh()
                    config = types.GenerateContentConfig(
                        system_instruction=SYSTEM_PROMPT, tools=gemini_tools(backend.schemas), temperature=0.2,
                        automatic_function_calling=types.AutomaticFunctionCallingConfig(disable=True))
                    notes.append("Tool list updated (library changed).")
                if fc.name not in VISION and res.get("ok") and (res.get("image_url") or res.get("path")):
                    img = backend.image(res)                 # e.g. an L2 task whose last image step was look
                    if img:
                        fr_parts = [types.FunctionResponsePart.from_bytes(data=img[0], mime_type=img[1] or "image/jpeg")]
                        res["image_attached"] = True
                if fc.name in VISION:
                    if res.get("ok"):
                        img = backend.image(res)
                        if img:
                            data, mime = img
                            fr_parts = [types.FunctionResponsePart.from_bytes(data=data, mime_type=mime or "image/jpeg")]
                            res["image_attached"] = True
                        else:
                            res["image_attached"] = False
                            notes.append("Camera returned ok, but image bytes could not be loaded; retry or use another camera.")
                        if fc.name == "find_color" and res.get("visible") is False:
                            notes.append("HSV filter missed, but the image is attached: inspect it directly, or try a viewing pose / another camera.")
                    else:
                        notes.append("Camera capture failed. Try a different camera from the enum once before giving up.")
                if not res.get("ok"):
                    err = str(res.get("error", ""))
                    if "unknown pose" in err or (fc.name in ("goto", "pick", "place") and "not one of" in err):
                        notes.append("Call list_poses and use only exact pose names it returns, or stop if the needed pose is missing.")
                    sig = (fc.name, json.dumps(args, sort_keys=True))
                    if sig == last_fail:
                        notes.append("This exact call failed twice in a row. Do not repeat it; adapt or call home and report.")
                    last_fail = sig
                    halt_reason = f"skipped after {fc.name} failed; inspect error before continuing"
                else:
                    last_fail = None
                    if fc.name not in READ_ONLY and not halt_reason:
                        halt_reason = f"skipped: one robot action ({fc.name}) per turn; inspect result before continuing"
                if max_calls >= 3 and max_calls - calls == 2:
                    notes.append(f"Budget warning: {max_calls - calls} tool calls remaining; finish up and call home.")
                if notes: res["note"] = " ".join(notes)
                print(f"          -> {short(res, verbose)}")
            model_res = {k: v for k, v in res.items() if k != "trace"}
            fr = types.FunctionResponse(name=fc.name, response=model_res, parts=fr_parts)
            if getattr(fc, "id", None): fr.id = fc.id
            parts.append(types.Part(function_response=fr))
        contents.append(types.Content(role="user", parts=parts))
        if budget_hit:
            refused += 1
            if refused >= 2:
                print("[agent] stopping: tool-call budget exhausted"); return False

def short(res, verbose):
    if verbose: return json.dumps(res)
    keep = {k: v for k, v in res.items() if k not in ("trace", "joints", "known", "parameters")}
    s = json.dumps(keep); return s if len(s) < 220 else s[:217] + "..."


# ------------------------------------------------------------------ dry run
def dry_run(task, backend):
    tools = offered(backend.schemas)
    print("=== tool schema offered to Gemini ===")
    print(json.dumps(tools, indent=1))
    print("\n=== tools by level (model is told to prefer the highest that fits) ===")
    for lv, tag in ((2, "L2 task"), (1, "L1 skill"), (0, "L0 primitive"), (None, "meta")):
        row = [s["name"] + (f"({s['library']['status']})" if s.get("library") else "")
               for s in tools if s.get("level") == lv]
        print(f"  {tag:13s} {', '.join(row) or '-'}")
    print("\n=== system prompt ===\n" + SYSTEM_PROMPT)
    poses = list(next((s for s in tools if s["name"] == "pick"), {}).get("parameters", {})
                 .get("properties", {}).get("name", {}).get("enum", []))
    words = task.replace(",", " ").split()
    named = [w for w in words if w in poses]
    view = next((p for p in ("camera_view", "above_table") if p in poses), None)
    work = [p for p in poses if p not in ("camera_view", "above_table")]
    src = named[0] if named else (work[0] if work else (poses[0] if poses else "pick_spot"))
    dst = named[1] if len(named) > 1 else (work[1] if len(work) > 1 else (poses[1] if len(poses) > 1 else "drop_spot"))
    color = next((w for w in words if w in ("teal", "red", "green", "blue", "yellow")), "teal")
    plan = [("list_poses", {})] + ([("goto", {"name": view})] if view else []) + [
            ("find_color", {"color": color, "camera": "wrist"}),
            ("pick", {"name": src}), ("place", {"name": dst}), ("home", {})]
    print(f"\n=== simulated plan for: {task!r} ===")
    for i, (n, a) in enumerate(plan, 1):
        print(f"[step {i}] {n}({json.dumps(a)})")
        if backend.mock:
            res = backend.call(n, a)
            print(f"          -> {short(res, False)}")
            if n == "pick" and res.get("holding") is False:
                print("          (holding false -> retry once)"); print(f"          -> {short(backend.call(n, a), False)}")
    if not backend.mock:
        print("(backend is REAL hardware: plan printed only, nothing executed)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("task", nargs="?", default="pick up the teal box from pick_spot and put it on drop_spot")
    ap.add_argument("--server", default=os.environ.get("ROARM_SERVER"), help="e.g. http://192.168.1.20:8765")
    ap.add_argument("--mock", action="store_true", help="local mock skills (ignored if --server is given)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--model", default=os.environ.get("GEMINI_MODEL", DEFAULT_MODEL))
    ap.add_argument("--max-calls", type=int, default=MAX_TOOL_CALLS)
    ap.add_argument("--list-models", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--min-level", type=int, default=0, help="1 = hide L0 primitives from the model")
    a = ap.parse_args()
    global MIN_LEVEL
    MIN_LEVEL = a.min_level
    if a.list_models:
        from google import genai
        c = genai.Client(api_key=os.environ.get("GEMINI_API_KEY") or os.environ.get("GOOGLE_API_KEY"))
        for m in c.models.list():
            if "generateContent" in (m.supported_actions or []): print(m.name)
        return
    backend = HttpBackend(a.server) if a.server else LocalBackend(a.mock)
    if a.dry_run: return dry_run(a.task, backend)
    ok = run(a.task, backend, a.model, a.max_calls, a.verbose)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
