"""Minimal RUA + Gemini loop over the RoArm-M3 skill server (and optionally the RUA station's SO-101).

Uses the RUA SDK's own Gemini adapter, hebbian_rua.client.llm.gemini.GeminiRobotTools
(generate_content with manual function calling, client-managed history).

  export GEMINI_API_KEY=...  GEMINI_MODEL=<model id>       # model ids: --list-models
  python run_gemini.py "pick up the teal box and put it on the drop spot"
  python run_gemini.py --list-models                      # what this key can call at the venue
  python run_gemini.py --dry-run "..."                    # list tools + build request, no network to Google
  python run_gemini.py --stub "..."                       # scripted fake Gemini replies, real SDK adapter, mock server only
  python run_gemini.py --with-station "..."               # + SO-101 tools from the RUA station (HEBBIAN_STATION_URL, :8792)

ROARM_URL (default http://127.0.0.1:8765) points at server.py; use the Windows host IP or --lan from WSL/other laptops.
"""

import argparse
import asyncio
import json
import os
import sys
from contextlib import AsyncExitStack

from google.genai import types
from hebbian_rua.client.llm.gemini import GeminiRobotTools

from roarm_tools import CombinedTools, RoArmTools

SYSTEM = """You control robot arms through tools. The RoArm-M3 tools start with roarm_.
RoArm rules: only use named poses from roarm_list_poses (never invent coordinates); to move an
object use roarm_pick(name=<where it is>) then roarm_place(name=<where it goes>); check the
"ok" and "holding" fields of every result and stop and explain if something failed.
Call one motion tool at a time. When the task is done, reply with a short summary and no tool call."""


def list_models() -> None:
    from google import genai
    for m in genai.Client().models.list():
        if "generateContent" in (m.supported_actions or []):
            print(m.name.removeprefix("models/"), "-", m.display_name)


def stub_responses():
    """Gemini-shaped replies for --stub: list poses, pick, place, then a final text answer."""
    def reply(*parts):
        return types.GenerateContentResponse(candidates=[types.Candidate(
            content=types.Content(role="model", parts=list(parts)), finish_reason=types.FinishReason.STOP)])
    call = lambda tool, **args: types.Part(function_call=types.FunctionCall(name=tool, args=args))
    yield reply(call("roarm_list_poses"))
    yield reply(call("roarm_pick", name="pick_spot"))
    yield reply(call("roarm_place", name="drop_spot"))
    yield reply(types.Part.from_text(text="Done (stub): moved the object from pick_spot to drop_spot."))


async def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("instruction", nargs="?", default="pick up the teal box and put it on the drop spot")
    ap.add_argument("--roarm-url", default=os.environ.get("ROARM_URL", "http://127.0.0.1:8765"))
    ap.add_argument("--model", default=os.environ.get("GEMINI_MODEL"))
    ap.add_argument("--max-turns", type=int, default=60)
    ap.add_argument("--list-models", action="store_true")
    ap.add_argument("--dry-run", action="store_true", help="stop before the first Gemini request")
    ap.add_argument("--stub", action="store_true", help="scripted LLM replies; refuses a non-mock server")
    ap.add_argument("--with-station", action="store_true", help="also load SO-101 tools from the RUA station")
    ap.add_argument("--station-arm", default="arm")
    ap.add_argument("--station-camera", action="append", default=[])
    a = ap.parse_args()
    if a.list_models:
        list_models(); return 0

    roarm = await asyncio.to_thread(RoArmTools.from_server, a.roarm_url)
    if a.stub and not roarm.server_mock:
        sys.exit("--stub sends real pick/place calls: run it only against `server.py --mock`.")

    async with AsyncExitStack() as stack:
        toolsets = [roarm]
        if a.with_station:
            # SO-101 (or the native RoArm Plant) through the RUA station: the SDK's own RobotTools.
            from hebbian_rua import RobotTools, StationClient
            station = await stack.enter_async_context(StationClient())        # HEBBIAN_STATION_URL
            lease = await stack.enter_async_context(station.holding_lease("roarm+so101 gemini"))
            toolsets.insert(0, RobotTools(station, lease, a.station_arm, a.station_camera))
        tools = CombinedTools(toolsets) if len(toolsets) > 1 else roarm
        gemini = GeminiRobotTools(tools)          # RUA SDK Gemini adapter, unchanged

        config = types.GenerateContentConfig(
            system_instruction=SYSTEM, tools=gemini.tools,
            automatic_function_calling=types.AutomaticFunctionCallingConfig(disable=True))
        print(f"roarm server {a.roarm_url} mock={roarm.server_mock} excluded={roarm.excluded}")
        print("tools:", [t.name for t in tools.tools])
        observation = await gemini.observe()
        history = [types.Content(role="user", parts=[types.Part.from_text(text=a.instruction)]),
                   observation.message]
        revisions = observation.revisions

        if a.dry_run:
            print(f"dry run: would call model={a.model!r} with {len(history)} messages and "
                  f"{len(config.tools[0].function_declarations)} function declarations; stopping before network.")
            return 0
        if a.stub:
            replies = stub_responses()
            generate = lambda: next(replies)
        else:
            if not a.model:
                sys.exit("Set GEMINI_MODEL (see --list-models).")
            from google import genai
            client = genai.Client()               # GEMINI_API_KEY / GOOGLE_API_KEY
            async def generate():
                return await client.aio.models.generate_content(model=a.model, contents=history, config=config)

        for turn_no in range(1, a.max_turns + 1):
            response = generate() if a.stub else await generate()
            turn = await gemini.execute(response, expected_revisions=revisions)
            history.extend(turn.messages)
            for r in turn.results:
                print(f"[{turn_no}] {r.call.name}({json.dumps(r.call.arguments)}) -> "
                      f"{'ERROR ' if r.is_error else ''}{r.text[:200]}")
            if not turn.results:
                print("model:", response.text)
                return 0
            if turn.should_stop:
                print("Stopping: a tool reported a fault or an unknown outcome.")
                return 1
            if a.with_station:                    # station commands are fenced by fresh revisions
                observation = await gemini.observe()
                history.append(observation.message)
                revisions = observation.revisions
        print("Stopping: max turns reached.")
        return 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
