# rua_adapter: RoArm-M3 skill server as Hebbian RUA SDK tools + Gemini

The RUA Python SDK has no custom-tool decorator. Its extension point is the provider-neutral types
(`RobotToolSpec` / `RobotToolCall` / `RobotToolResult` / `RobotObservation`) and "route mixed toolsets
yourself" (vendor/rua/docs/write-your-own-loop.md). `roarm_tools.RoArmTools` has the same surface as
`hebbian_rua.RobotTools` (`.tools`, `observe()`, `execute()`), so the SDK's own `GeminiRobotTools` drives it unchanged.
It loads every tool from `GET /skills` as `roarm_<name>` and leaves out save_pose, teach_pose, record_scene and any tool marked `operator`.
Tools carry a level (docs/skill_levels.md). `from_server(url, min_level=1)` hides the L0 primitives, and `.tools` re-reads the list after `define_skill`/`promote_skill`.
Each call is forwarded to `POST /call` with a 180 s timeout. Calls run one at a time, and a timeout marks the result `interrupted` (outcome unknown), which stops the loop.
`CombinedTools` puts the station's SO-101 `RobotTools` and `RoArmTools` behind one Gemini adapter (`run_gemini.py --with-station`).

## Install (Python >= 3.12)
    uv venv -p 3.12 rua_adapter/.venv && uv pip install -p rua_adapter/.venv/bin/python "hebbian-rua[gemini]==0.1.9"
This is the PyPI wheel (manylinux/macOS arm64), which includes the Rust `_native` extension. To build from the clone instead,
you need Rust and maturin: `uv pip install -p rua_adapter/.venv/bin/python -e "vendor/rua[gemini]"` (not tried here because there is no cargo).
The clone is vendor/rua, samyooole/rua@8600157 (rua-kopitiam-uncles, SDK 0.1.8). Its Python llm API matches 0.1.9.

## Run (from rua_adapter/, using .venv/bin/python)
    python roarm_tools.py http://127.0.0.1:8765             # list the tools the model will see
    python run_gemini.py --list-models                       # at the venue: model ids this GEMINI_API_KEY can call
    GEMINI_MODEL=<id> python run_gemini.py "pick up the teal box and put it on the drop spot"
    python run_gemini.py --dry-run "..."                     # build tools + request, stop before calling Google
    python run_gemini.py --stub "..."                        # scripted Gemini replies through the real SDK adapter (needs a mock server)
    HEBBIAN_STATION_URL=http://<station>:8792 python run_gemini.py --with-station --station-camera wrist "..."
Set `ROARM_URL` / `--roarm-url` to the server. WSL2 here runs in NAT mode and cannot reach Windows 127.0.0.1, and the Windows firewall
blocked a `--lan` server at 172.28.160.1. So either run the adapter on Windows-side networking (no Windows wheel exists, so use WSL
mirrored networking or a firewall rule), or start a mock server with WSL python.

## Tested 2026-11-28 against `python3 server.py --mock --port 8777`, WSL (killed afterwards)
- Listing through the SDK: 14 tools, save_pose excluded, all 14 accepted as `FunctionDeclaration`s by `GeminiRobotTools.tools`.
- Forwarded calls: `roarm_goto(drop_spot)` returned ok. An operator tool and a bad enum came back as `is_error`. `observe()` and `roarm_look` worked (mock PNGs are not attached because the SDK labels every image jpeg).
- `run_gemini.py --dry-run` with no API key: stopped before the network call. `--stub`: list_poses, pick, place and the final text went through `GeminiRobotTools.execute`.
- `CombinedTools` with a fake SO-101 toolset: routing, revision passthrough and an unknown-tool error all behaved.
- **Not tested:** a real Gemini call (no key), a real RUA station or SO-101, the real arm, the Windows-side server from WSL.

## Remaining gap to a native RUA Plant driver
This adapter is a second toolset next to RUA, not RUA driving the arm, so station motion checks, leases and revisions do not cover the RoArm.
To go native you need vendor/hebbian-roarm-m3 @ roarm-safety-fixes (9b5eafc: adopt a torque-on arm, hold before torque, no auto torque-off, DTR low, verified limits).
Wire it into rua/server-core/src/roarm_m3/driver.rs (`Plant` + `GuardedArm`). Tighten the profile TOML (URDF limits, effort limits, keep-outs).
Fix the guard's 30 s hold release, which must never torque off. Get the serial path from WSL working (usbipd or a TCP bridge).
Measure T:105 rate and ack framing. Add the backlash downhill approach at the trajectory endpoint layer. See docs/hackathon_research.md sections 3-4.
