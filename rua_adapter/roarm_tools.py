"""RoArm-M3 skill server -> Hebbian RUA SDK tools.

The RUA Python SDK (hebbian_rua) has no "register a custom tool" decorator. Its
documented extension point (vendor/rua/docs/write-your-own-loop.md, "For other
SDKs or mixed toolsets, use the provider-neutral types above and route calls
yourself"; examples/python/agent_quickstart.py AgentRobotTools) is:

  * describe each tool as a `hebbian_rua.RobotToolSpec(name, description, parameters_schema)`
  * accept the model's calls as `hebbian_rua.RobotToolCall(call_id, name, arguments)`
  * answer with `hebbian_rua.RobotToolResult(call, text, is_error, halt, interrupted, data=...)`
  * observations are `hebbian_rua.RobotObservation(text, cameras, data=..., revisions=...)`

`RoArmTools` implements exactly the surface of `hebbian_rua.RobotTools` that the SDK's
provider adapters use (`.tools`, `await .observe()`, `await .execute(calls, expected_revisions=...)`),
so `hebbian_rua.client.llm.gemini.GeminiRobotTools(RoArmTools(...))` drives our arm unchanged.
`CombinedTools` routes one model's calls across several toolsets, e.g. the station-backed
`RobotTools` for the SO-101 plus `RoArmTools`, behind one Gemini adapter.

Every call is forwarded to POST {base_url}/call {"skill", "args"} of server.py.
"""

from __future__ import annotations

import asyncio
import json
import urllib.error
import urllib.request
from collections.abc import Mapping, Sequence
from copy import deepcopy

from hebbian_rua import RobotObservation, RobotToolCall, RobotToolResult, RobotToolSpec

DEFAULT_URL = "http://127.0.0.1:8765"
# Operator/teaching tools never offered to the model (plus anything server.py flags "operator": true).
OPERATOR_TOOLS = frozenset({"save_pose", "teach_pose", "record_scene"})
# pick/place run 50-80 s on the real arm; leave headroom for a slow re-aim.
CALL_TIMEOUT_S = 600.0   # pick_cube with self-healing retries can take 3-4 min on the real arm
LIST_TIMEOUT_S = 10.0


import shutil
import subprocess


def _curl_exe(url: str, body: dict | None, timeout: float) -> bytes:
    """WSL fallback: WSL often can't reach a server bound to Windows 127.0.0.1, but Windows' own curl.exe can."""
    cmd = ["curl.exe", "-s", "-m", str(int(timeout))]
    inp = None
    if body is not None:
        cmd += ["-X", "POST", "-H", "Content-Type: application/json", "--data-binary", "@-"]
        inp = json.dumps(body).encode()
    r = subprocess.run(cmd + [url], input=inp, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       timeout=timeout + 5, stdin=None if inp is not None else subprocess.DEVNULL)
    if r.returncode != 0:
        raise OSError(f"curl.exe failed ({r.returncode}): {r.stderr.decode(errors='replace')[:200]}")
    return r.stdout


def _http_json(url: str, body: dict | None, timeout: float) -> object:
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method="GET" if body is None else "POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=min(timeout, 3.0) if body is None else timeout) as resp:
            return json.loads(resp.read())
    except (urllib.error.URLError, OSError):
        if shutil.which("curl.exe"):
            return json.loads(_curl_exe(url, body, timeout))
        raise


def _http_bytes(url: str, timeout: float) -> bytes:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            return resp.read()
    except (urllib.error.URLError, OSError):
        if shutil.which("curl.exe"):
            return _curl_exe(url, None, timeout)
        raise


class RoArmTools:
    """RUA-SDK-shaped toolset for the RoArm-M3 skill server.

    `prefix` namespaces tool names ("roarm_pick") so they cannot collide with the
    RUA station tools (action_sequence, preview_pose, stop, observe) when combined.
    `dry_run=True` lists real tools but answers calls locally without POSTing.
    Calls run one at a time: the arm has one serial owner and server.py serialises anyway.
    """

    def __init__(self, skills: Sequence[Mapping], *, base_url: str = DEFAULT_URL, prefix: str = "roarm_",
                 call_timeout_s: float = CALL_TIMEOUT_S, exclude: frozenset[str] = OPERATOR_TOOLS,
                 dry_run: bool = False, attach_images: bool = True, arm: str = "roarm") -> None:
        self.base_url = base_url.rstrip("/")
        self.prefix = prefix
        self.call_timeout_s = call_timeout_s
        self.dry_run = dry_run
        self.attach_images = attach_images
        self.arm = arm
        self._exclude, self._query = exclude, ""
        self._set_skills(skills)

    def _set_skills(self, skills: Sequence[Mapping]) -> None:
        self.excluded = sorted(s["name"] for s in skills if s["name"] in self._exclude or s.get("operator"))
        self._skills = {s["name"]: s for s in skills if s["name"] not in self.excluded}

    def refresh(self) -> None:
        """Re-read GET /skills (blocking): picks up library skills added by define_skill / promote_skill."""
        listing = _http_json(self.base_url + "/skills" + self._query, None, LIST_TIMEOUT_S)
        self._set_skills(listing["skills"])

    @classmethod
    def from_server(cls, base_url: str = DEFAULT_URL, min_level: int | None = None, max_level: int | None = None,
                    **kwargs) -> "RoArmTools":
        """GET /skills and build the toolset (blocking; call before the event loop or via to_thread).
        Tools carry a level (0 primitive, 1 skill, 2 task; meta tools none): min_level=1 hides L0 primitives."""
        lim = {k: v for k, v in (("min_level", min_level), ("max_level", max_level)) if v is not None}
        query = ("?" + "&".join(f"{k}={v}" for k, v in lim.items())) if lim else ""
        listing = _http_json(base_url.rstrip("/") + "/skills" + query, None, LIST_TIMEOUT_S)
        tools = cls(listing["skills"], base_url=base_url, **kwargs)
        tools._query = query
        tools.server_mock = bool(listing.get("mock"))
        return tools

    # ---- RobotTools surface used by GeminiRobotTools / OpenAIRobotTools / AnthropicRobotTools
    @property
    def tools(self) -> list[RobotToolSpec]:
        return [RobotToolSpec(name=self.prefix + name,
                              description=f"[RoArm-M3] {s.get('description', '')}".strip(),
                              parameters_schema=deepcopy(s["parameters"]))
                for name, s in self._skills.items()]

    def owns(self, tool_name: str) -> bool:
        return tool_name.startswith(self.prefix) and tool_name[len(self.prefix):] in self._skills

    async def observe(self, note: str = "") -> RobotObservation:
        """Text observation from `status` + `list_poses` (no camera; call roarm_look for images)."""
        data = {}
        for skill in ("status", "list_poses"):
            if skill in self._skills:
                data[skill] = await self._post(skill, {})
        text = "RoArm-M3 (arm frame mm: x forward, y left, z up):\n" + json.dumps(data, default=str)
        if note:
            text += "\n" + note
        return RobotObservation(text, {}, data=data, revisions={})  # no RUA revisions: not a station arm

    async def execute(self, calls: Sequence[RobotToolCall], wrap=None, *, expected_revision: int | None = None,
                      expected_revisions: Mapping[str, int] | None = None) -> list[RobotToolResult]:
        """Execute in order (never concurrently). Revisions are accepted for API parity and ignored."""
        results = []
        for call in calls:
            async def run(c: RobotToolCall = call) -> RobotToolResult:
                return await self._execute_one(c)
            results.append(await (wrap(call, run) if wrap is not None else run()))
            if results[-1].halt or results[-1].interrupted:
                # Outcome unknown: refuse the rest of the batch rather than move on a stale plan.
                for rest in calls[len(results):]:
                    msg = "Skipped: an earlier call in this batch did not complete"
                    results.append(RobotToolResult(rest, json.dumps({"ok": False, "error": msg}),
                                                   is_error=True, interrupted=True, data=msg))
                break
        return results

    async def execute_one(self, call: RobotToolCall, **_: object) -> RobotToolResult:
        return (await self.execute([call]))[0]

    # ---- internals
    async def _execute_one(self, call: RobotToolCall) -> RobotToolResult:
        if not self.owns(call.name):
            msg = f"unknown or operator-only tool {call.name!r}"
            return RobotToolResult(call, json.dumps({"ok": False, "error": msg}), is_error=True, data=msg)
        if not isinstance(call.arguments, dict):
            msg = f"arguments must be a JSON object, got {call.arguments!r}"
            return RobotToolResult(call, json.dumps({"ok": False, "error": msg}), is_error=True, data=msg)
        skill = call.name[len(self.prefix):]
        if self.dry_run:
            data = {"ok": True, "dry_run": True, "skill": skill, "args": call.arguments}
            return RobotToolResult(call, json.dumps(data), is_error=False, data=data)
        try:
            data = await self._post(skill, dict(call.arguments))
        except (TimeoutError, urllib.error.URLError, OSError, ValueError) as e:
            # The arm may still be moving or have finished: tell the loop the outcome is unknown.
            msg = f"RoArm call {skill} failed; outcome unknown: {type(e).__name__}: {e}"
            return RobotToolResult(call, json.dumps({"ok": False, "error": msg}), is_error=True,
                                   interrupted=True, data=msg)
        if isinstance(data, dict) and data.get("tools_changed"):
            try:   # new/promoted library skill: update .tools (adapters that cached declarations must rebuild them)
                await asyncio.to_thread(self.refresh)
            except (urllib.error.URLError, OSError, ValueError):
                pass
        cameras = await self._images(data, skill) if self.attach_images else {}
        ok = isinstance(data, dict) and bool(data.get("ok"))
        return RobotToolResult(call, json.dumps(data, default=str), is_error=not ok, data=data, cameras=cameras)

    async def _post(self, skill: str, args: dict) -> object:
        return await asyncio.to_thread(_http_json, self.base_url + "/call", {"skill": skill, "args": args},
                                       self.call_timeout_s)

    async def _images(self, data: object, skill: str) -> dict[str, bytes]:
        url = data.get("image_url") if isinstance(data, dict) else None
        if not url:
            return {}
        try:
            blob = await asyncio.to_thread(_http_bytes, self.base_url + url, LIST_TIMEOUT_S)
        except (urllib.error.URLError, OSError):
            return {}
        # The SDK adapters label every camera image image/jpeg; only attach real JPEGs.
        return {f"roarm_{data.get('camera', skill)}": blob} if blob[:2] == b"\xff\xd8" else {}


class CombinedTools:
    """Route one model's tool calls across several RobotTools-shaped toolsets.

    Example (SO-101 on the RUA station + RoArm-M3 on server.py), see run_gemini.py --with-station:
        robot = RobotTools(station, lease, "arm", ["wrist"])          # RUA SDK, station :8792
        tools = CombinedTools([robot, RoArmTools.from_server(url)])
        gemini = GeminiRobotTools(tools)                               # SDK adapter, unchanged
    Tool names must be unique across toolsets (RoArmTools prefixes "roarm_").
    """

    def __init__(self, toolsets: Sequence[object]) -> None:
        self.toolsets = list(toolsets)
        names = [t.name for ts in self.toolsets for t in ts.tools]
        dupes = sorted({n for n in names if names.count(n) > 1})
        if dupes:
            raise ValueError(f"Tool names collide across toolsets: {dupes}")

    @property
    def tools(self) -> list[RobotToolSpec]:
        return [t for ts in self.toolsets for t in ts.tools]

    def _owner(self, name: str):
        return next((ts for ts in self.toolsets if any(t.name == name for t in ts.tools)), None)

    async def observe(self, note: str = "") -> RobotObservation:
        parts = [await ts.observe() for ts in self.toolsets]
        cameras: dict[str, bytes] = {}
        revisions: dict[str, int] = {}
        for p in parts:
            cameras.update(p.cameras)
            revisions.update(p.revisions)
        text = "\n\n".join(p.text for p in parts) + (f"\n{note}" if note else "")
        return RobotObservation(text, cameras, data=[p.data for p in parts], revisions=revisions)

    async def execute(self, calls: Sequence[RobotToolCall], wrap=None, *, expected_revision: int | None = None,
                      expected_revisions: Mapping[str, int] | None = None) -> list[RobotToolResult]:
        by_owner: dict[int, list[tuple[int, RobotToolCall]]] = {}
        out: list[RobotToolResult | None] = [None] * len(calls)
        for i, call in enumerate(calls):
            ts = self._owner(call.name)
            if ts is None:
                msg = f"unknown tool {call.name!r}"
                out[i] = RobotToolResult(call, msg, is_error=True, data=msg)
            else:
                by_owner.setdefault(id(ts), []).append((i, call))
        for ts in self.toolsets:
            batch = by_owner.get(id(ts))
            if not batch:
                continue
            arm = getattr(ts, "arm", None)
            revs = {k: v for k, v in (expected_revisions or {}).items() if k == arm} or None
            results = await ts.execute([c for _, c in batch], wrap, expected_revisions=revs)
            for (i, _), r in zip(batch, results, strict=True):
                out[i] = r
        return [r for r in out if r is not None]


if __name__ == "__main__":  # quick listing: python roarm_tools.py [url]
    import sys
    t = RoArmTools.from_server(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_URL)
    print(f"mock={t.server_mock} excluded={t.excluded}")
    for spec in t.tools:
        print(f"  {spec.name}: {spec.description[:70]}")
