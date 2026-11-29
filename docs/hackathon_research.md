# Hebbian hackathon: what RUA/ORA are, and how to put our RoArm-M3 on them

Researched 2026-11-28. Nothing was run on the arm and no COM port was opened. The repos were cloned read-only at:
`samyooole/hebbian-roarm-m3@cc282a3`, `samyooole/rua@8600157` (branch `rua-kopitiam-uncles`),
`Hebbian-Robotics/so101@0851021`, `fast-rua/ORA@ccd1801` (v0.1.0). Line numbers below refer to these commits.

## 1. The event (hebbianrobotics.com/hackathon + /hackathon/hq)

- **Hebbian x Gemini Robotics and Physical AI Hackathon**, **Sun 29 Nov 2026, 09:00–19:00 SGT**, Lorong AI,
  69 Ayer Rajah Cres, Singapore. In person only. Teams of **exactly 4**, aged 18+. Registration closed 25 Nov and needed host approval.
- **Required stack: "hebbian's RUA SDK and google's gemini 4".** **Each team gets an SO-101**. Extra robots are
  "bring your own (optional)". The RoArm-M3 is not mentioned anywhere, so ours would be a BYO second robot.
- Schedule: hacking 10:30, **submission hard stop 17:00**, live finals 18:00 (top 5 teams, 3 min pitch + 2 min Q&A), winners 19:00.
- Submission: a one-liner on the team, one paragraph of narrative, a **1-minute public YouTube demo**, and a GitHub repo.
  Submissions in any other format "may be voided".
- Judging: innovation & creativity ("how did you work around the constraints?"), reliability ("does it actually
  work?"), x factor, and style ("did the room gasp?"). No weights are given. Prizes: US$2.5k + Mac Mini, $1.25k, $750.
- Discord: discord.gg/5ukdpRu6a. Pre-reading: github.com/Hebbian-Robotics/rua.

**Implication:** the judged path is **RUA + Gemini on the provided SO-101**. The RoArm only helps if it runs under
RUA (which is the friend's driver) or as a clearly separate second arm. "Reliability" is a judging criterion, so a RoArm
that falls over or misses by 15 mm on stage costs points.

## 2. What the pieces are, in plain terms

**RUA (Hebbian Robot-Use Agents)** is a station server, written in Rust, that owns the arm. You write the LLM loop and RUA
gives it robot tools. The station has an HTTP API (`:8792`), a compiler/runtime for action sequences, a motor
controller process with a 20–50 Hz loop, a planner/IK that uses the URDF, a separate **guard** process, and a
LiveKit camera companion. Python, TS and Rust SDKs wrap it, with ready adapters for OpenAI, Anthropic and **Gemini**
(`rua/hebbian_rua/client/llm/gemini.py`). Model-facing calls are `observe()` (state + camera JPEGs) and
`move_to_pose(xyz m, GraspOrientation)`, `move_to_joints`, `set_gripper(0..1)`, `rehome`, `stop`
(`rua/docs/write-your-own-loop.md`). There is also a browser viewer for manual control and a CLI.

**How a robot driver plugs into RUA:**
1. A standalone hardware crate. `Hebbian-Robotics/so101` is the reference: serial I/O, preflight, torque enable
   *at the measured pose*, feedback, goals, recovery. It knows nothing about the station.
2. A thin adapter in `rua/server-core/src/<robot>/driver.rs` that implements the `Plant` trait
   (`read_feedback_into`, `command(positions)`, `command_gripper`, `preflight`, `enable`, `release`,
   `observe_recovery`, `hold_recovery`, `enable_recovery`) plus `GuardedArm` (`read`, `release`) for the guard.
3. A profile TOML (`driver = "roarm_m3"`, a `[roarm_m3]` section, and limits/tracking/effort) that extends a description
   profile pointing at a URDF/MJCF (`rua/robots/roarm-m3/`). It is launched with
   `cargo run -p hebbian-rua-server -- serve --profile X.toml`. `config`, `check-arm` and `disable` are maintenance commands
   (`rua/docs/roarm-m3-hardware.md:63-101`).

**ORA (fast-rua/ORA, "Open Robot-Use Agents")** is a separate harness from FastRUA. It runs an LLM operating a robot through
images and tools, zero-shot, and in "code mode" the model writes Python against the tools. Its emphasis is on benchmarks
(LIBERO, RoboTwin, RoboDojo, needing a 32 GB+ GPU) plus sealed, replayable runs. For a real robot it has a
**`CellAdapter`** protocol (`ORA/ora/cell/adapter.py:108`: `Reader.read`, `Held.command/set_mode/grip/release`,
`Kinematics.ik/tcp/...`, a `CameraDriver`). Today the only real cell is a bimanual I2RT YAM on CAN with **RealSense
RGB-D** cameras and a depth service (`ORA/docs/usage/real-cells.md`). Our arm would need a new backend, and we have no depth cameras.
**Verdict: don't target ORA for tomorrow.** Borrow its ideas instead: code mode, operator approval of each motion, sealed run logs.

## 3. Review: hebbian-roarm-m3 + rua `docs/roarm-m3-hardware.md` vs what we verified

The friend's design is careful and mostly right in spirit: avoid the firmware IK, one serial owner, a worker thread,
stale-state faults. The problems are concentrated in **torque handling**, which on this arm is dangerous. In order of severity:

**A. Blockers / safety (fix before any powered run)**
1. **Torque-off is a fast fall, and the stack releases torque all the time.** The contract says *"The guard must release
   all joints when the controller exits"* (`hebbian-roarm-m3/docs/hardware-contract.md:114`). The runbook says *"Stop the station
   with Ctrl-C. The guard must release the arm"* (`rua/docs/roarm-m3-hardware.md:144`) and step 5 tells you to `disable`
   right after boot (`:90-101`). The guard also releases after `hold_limit_seconds = 30` (`rua/profiles/roarm-m3-common.toml`).
   On our arm `{"T":210,"cmd":0}` from home swings the upper arm **backward at speed** and the forearm flips over, ending at s≈−1.6,
   e≈3.03 with no serial feedback for about 4.4 s (NOTES "Torque off = FAST FALL"). The runbook only says *"Do not move the arm by
   hand until every joint is free"* (`:101`). It needs a loud warning, and release must never be automatic unless the arm is
   at a supported rest pose.
2. **Preflight refuses an arm that has torque on, but our arm always boots with torque on.** `preflight()` returns
   `TorqueAlreadyOn` if any switch is 1 (`hebbian-roarm-m3/src/driver.rs:90-94`). `enable()` and `hold_recovery()` both
   go through it (`rua/server-core/src/roarm_m3/driver.rs:169-188`). The firmware homes and holds torque at boot (NOTES "Known
   states"), so the only documented way into RUA is "disable first", which means a fall. We need an "adopt" path: torque on +
   fresh state + pose inside limits, then accept as enabled.
3. **Torque-on can jump to a stale goal.** `enable()` sends `T:210 cmd 1` straight away (`driver.rs:117-123`) and only
   checks drift *afterwards*. Our teach code first sets every joint's goal to the measured pose (`roarm.py` `hold_here()`, T:101
   per joint) and refuses to re-enable without fresh feedback. That was learned after a crash left the arm limp.
   A drift check of 0.05 rad fires only after the jump has already happened.
4. **DTR/RTS on port open can reboot the ESP32, and a reboot re-runs boot homing, which moves the arm.**
   `SerialTransport::open` is a plain `serialport::new(path, baud).open()` (`src/transport.rs:41-48`) with no DTR/RTS
   control. Linux asserts both lines on open, and on Windows serialport-rs sets them in its DCB. We force both low *before*
   opening (`roarm.py:276-285`; NOTES "Connection": "pulsing RTS resets the ESP32"). The Rust side needs to be tested with the arm parked,
   or it should open through our Windows bridge (section 4).
5. **The URDF joint limits are far wider than what we've verified, and RUA uses the URDF limits** (`--urdf-limits`,
   `rua/docs/hardware.md:20`). URDF: shoulder ±1.5708, elbow 0..2.95, wrist ±1.5708 (`rua/robots/roarm-m3/robot.urdf:197,205,213`).
   Our verified ranges: **b ±1.2, s −0.85..0.62, e 1.25..2.1, t −0.8..1.2** (`roarm.py:429`). Shoulder `+` leans toward the
   monitor, and the elbow below about 1.3 hit the box/monitor side. The profile has a single flat `surface_guard` at 0 and no keep-outs,
   so it has none of our table plane + 25 mm floor, the sag margin, or the screen/laptop planes.
6. **The effort limits do nothing.** `joint_effort_limits = [1000,...]` "raw-load placeholders"
   (`examples/mujoco_sim/profiles/roarm-m3-hardware.toml`). Our loads: holding is 20–140, we abort at |load| > 400 (`roarm.py:313`),
   and the gripper stalls at around −300. ST3215 load is in 0.1 % units, so 1000 = 100 % and would never trip.

**B. Wrong or missing facts**
7. **Which USB-C port.** The runbook says only "the ESP32 USB port" (`roarm-m3-hardware.md:15`) and `/dev/ttyUSB*` (`:25`).
   The base has **two** USB-C ports, each with a CP2102N. Ours: serial `10E98346…` = the live JSON port (COM4). Serial `FC00606F…` (COM3) is
   silent. Under WSL you need `usbipd` to attach the *right* one, and the `/dev/serial/by-id/...10E98346...` path to tell them apart.
8. **Power / "Init failed".** Nothing in the runbook covers it. If the ESP32 boots on USB power alone (12 V absent **or the base
   switch off**), T:100 prints `Init failed, skip moveInit.`, servos 11,12,14–17 "fail", `v=0`, and the joints read placeholder ±π.
   The fix is to switch on, then reboot the ESP32. Their `validate()` rejects `v<=0` as `InvalidVoltage` (`src/protocol.rs`, `validate`),
   which is safe but cryptic. Add a clear message.
9. **Gripper range.** They assume `1.08 rad open` (`hardware-contract.md:43`; `config.rs:57`; profile `gripper_open_firmware_radians
   = 1.08`). We measured **3.1 = closed (0 mm), 2.8≈27, 2.5≈47, 2.2≈59, 1.9≈76, 1.6≈90 mm**. Nothing below 1.6 has been
   tested (`GRIP_TABLE`, NOTES "Gripper opening"). Use 1.6 as `open` until 1.08 is checked slowly. The jaw is a "crocodile": one fixed jaw (the
   taped one, which is also the reported tip) and one swinging jaw. It is not a parallel gripper, so RUA's "parallel-jaw" description
   (`rua/profiles/roarm-m3-description.toml`) and jaw-centred grasp planning will be off by half the opening.
10. **Gripper load exists.** *"The gripper load is not in the documented feedback"* (`design.md:175`). Our firmware sends `tG`
    (example: −300 at stall). They parse it as optional (`protocol.rs:246`) but the adapter drops it (`efforts: arm_loads()`). It's a useful contact signal.
11. **The `x,y,z` feedback is FK, not IK.** *"come from the vendor inverse kinematics"* (`hardware-contract.md:95`). They are the
    firmware's FK of the measured joints, and our 27-sample fit matches them to 1.4 mm RMS. They are fine as a sanity check, and as the
    closed-loop signal we use in `move_xyz`. `x,y,z` is the **fixed-jaw tip** (confirmed by DLT on tape pixels).
12. **Joint directions / offsets: their defaults look right.** I ran FK on `rua/robots/roarm-m3/robot.urdf` with `joint_signs=[1,1,1,1,1]`
    and zero offsets, and compared it with our `kin.fk` at 6 poses. b, s, e and t all move the tip the same way (e.g. +0.1 shoulder:
    x +19, z −35 in both). Reach matches to about 2–3 mm. There is a **constant ≈50 mm z offset**: URDF `base_link` is about 50 mm below the
    firmware origin. Wrist roll and gripper signs are unchecked. Table check (setup 1): table z ≈ −129 mm in the firmware frame at the
    base, so `base_link` sits about **0.079 m** above the table, against the profile's `0.0701`. Re-teach for setup 2.
13. **Gravity backlash is not modelled.** RUA tracking uses `static_margin 0.1 rad`, `settled_error 0.05 rad`. Our arm stops short
    by **elbow +0.045, shoulder +0.03–0.045 rad when moving uphill** (−s/−e). Leaning forward, the shoulder overshoots by about +0.02. That is roughly
    15 mm of tip error, which RUA will call "settled". We fix it with a downhill final approach (`APPROACH` s −0.06, e −0.08, then
    the goal) plus closed-loop re-aim on measured xyz, which gets 0.5–1.9 mm (NOTES "Backlash", "Own IK"). The base has about 0.02 rad deadband.
14. **Firmware IK (T:104).** They already ban T:103/104/1041 (`design.md:75`), which is correct. For the record: T:104 lands 6–25 mm low and
    **ignores small re-aims** (only the wrist moves). Keep it banned.
15. **Ack framing is a guess.** The worker writes a command and then *requires one reply line* (`src/worker.rs` `request()`:
    `write_line` then `read_line`). The runbook asks you to measure whether T:102/T:106/T:210 ack at all (`hardware-contract.md:54`).
    Our code never relies on a reply. If the firmware is silent, every command fails with a timeout. If it prints extra lines
    (`Init failed…`, boot logs), the request/reply pairing slips by one. Measure this before anything else, and make the parser skip lines that aren't JSON.
16. **Timing right after torque changes.** `read_timeout 250 ms` and `maximum_state_age 100 ms` (`config.rs:116-118`). We saw T:105 time
    out right after T:210 (NOTES "Table", the teach crash) and no feedback for about 4.4 s during a fall. The worker should retry, not fault and release.
17. **Small things.** The `spd` field is labelled `speed_steps_per_second`. The adapter always sends `spd 0` (= max) with `acc 10`
    (`rua/.../roarm_m3/driver.rs:151`), so speed relies entirely on RUA streaming small steps at 20 Hz. If the station stalls with a goal
    in flight, the arm finishes that step at full speed. Wi-Fi HTTP returns only `{"ok":1}`, so "no Wi-Fi for control" is correct. The
    folded post-fall pose (e 3.03 > 2.95, s −1.6 < −1.57) is *outside* the URDF limits, so RUA can't recover from it. Recovery is
    `./arm torque on` then `./arm home`.

**What they got right, and what we don't have measured:** one serial owner, a worker thread with depth-1 goal replacement, state-age faults, the
voltage window, all-joint torque, no temperature data. We have **not** measured the T:105 rate, command latency, or whether T:102 ever
acks. Those are their open questions and still open for us too.

## 4. Integration plan (prioritised, smallest safe path)

**0. Decide the scope (10 min).** The SO-101 is provided and is the supported RUA robot. Build the demo on it. Add the
RoArm only if steps 1–4 pass tonight. A fallback that reuses all our safety work: a small **Gemini tool loop that calls `roarm.py`**
(`move_xyz`, `g_for_width`, `snap`) as a second arm next to the RUA-driven SO-101.

**1. Serial path from WSL (no code change to the Rust stack).** Pick one:
   - (a) *Recommended:* **Windows-side bridge.** About 40 lines of Windows Python that reuse `roarm.open_serial()` (DTR/RTS held low)
     and expose COM4 as a TCP socket. On the Rust side add a `TcpTransport` (the `Transport` trait is two methods,
     `src/transport.rs:16-29`). This keeps our `./arm` tools usable whenever the station is stopped, and avoids the open-time reset.
   - (b) `usbipd-win` attach of the CP2102N with serial `10E98346…` (`cp210x.ko` is present in our WSL kernel). This needs a Windows admin
     install, it detaches COM4 from Windows (so our tools stop working), and DTR/RTS-on-open must be tested with the arm parked.
   Only one process can own the port at a time. Never run `./arm` while the station is up.

**2. Read-only bring-up.** `check-arm` (`roarm-m3-hardware.md:81`) with the arm homed by its own boot. Confirm the fields match our
   `./arm status`. Log 10 s of T:105 for the rate. Send one T:105 by hand and one harmless T:106 (gripper 3.1→3.0) to see whether acks exist (item 15).

**3. Patch the driver before any enable (in the friend's repo, as a PR from them):**
   - `adopt()` / enable-from-torque-on: fresh state, voltage ≥ 11 V, all joints inside **our** ranges → send T:102 = measured
     pose → mark enabled. No T:210 cmd 0 anywhere in automatic paths.
   - Exit / guard timeout / fault: **hold torque** (stop streaming). Release is allowed only from an explicit operator command, with a
     "support the arm" confirmation. Set `hold_limit_seconds` to effectively infinite.
   - Before any T:210 cmd 1: send T:102 = measured pose first (our `hold_here`).
   - Parser: skip lines that aren't JSON. Retry T:105 after torque changes.

**4. Profile values from our data** (`~/.config/rua/roarm-m3.toml`): port = bridge or by-id path; signs `[1,1,1,1,1]`, offsets 0
   (verify roll); gripper closed 3.13 / open **1.6**; `min_voltage_volts 11.0`; effort limits around 400 raw (and a unit
   that matches); joint limits **clamped to our verified ranges** (write a URDF copy with b ±1.2, s −0.85..0.62, e 1.25..2.1,
   t −0.8..1.2), and `base_poses.arm` z ≈ 0.079 (re-check against a setup-2 table teach); `surface_guard.leeway` ≥ 0.025;
   `default_joint_speed` 0.2 for the first runs.

**5. First motion:** the runbook's `move-joints 5,0,90,0,0 deg` at 10 deg/s is inside our ranges, so it is an OK first test, with a hand on
   the 12 V switch and nothing behind the base (the fall/swing zone is behind-right). Then compare the measured tip with `kin.fk`.

**6. Accuracy.** RUA's IK is open-loop on the URDF, so expect about 15 mm uphill error (item 13). Cheapest fixes, in order: (i) in the adapter,
   add a downhill final approach to every goal that ends with an uphill move (port `APPROACH` from `roarm.py`); (ii) grasp with
   generous jaw margins and a wide opening (g 1.9 ≈ 76 mm); (iii) do the final alignment with the wrist camera, by having the LLM nudge `move_to_pose` in 5 mm steps.

**7. Safety we must not lose.** RUA won't know about our keep-out planes. For the demo, physically clear the area in front of the arm (monitor
   side) and behind it (fall zone). Alternatively, the friend can add RUA "surface/keep-out" config if it exists, but I found only a flat `surface_guard`.

**Cameras/vision.** RUA wants **named camera feeds through LiveKit**: a LiveKit Cloud project (`lk cloud auth` or `LIVEKIT_URL/KEY/SECRET`), plus FFmpeg or
`--no-recording` (`rua/docs/cameras.md`, `windows-wsl.md`). The agent gets JPEG snapshots by name (`--camera wrist`). Three routes for our 4 webcams:
- **Phone-invite / browser capture** (the easiest under WSL). `phone-invite <label>` makes a URL. Open it in a **Windows browser** tab per webcam
  and pick the device, and the feed appears as `phone_<label>`. No USB forwarding is needed. The tool also supports an actual phone.
- `usbipd` attach of the webcams into WSL, then `rua serve --camera wrist=N --camera overhead=M`. `uvcvideo.ko` is present, but UVC over
  usbip is bandwidth-limited and flaky with 4 cameras.
- Name the **wrist cam `wrist`**. RUA's registry can bind it by USB VID:PID:serial (`cameras.toml`).
No depth is required by RUA (ORA's real cells do need RGB-D). The RTX 3090 eGPU is only useful for local perception (e.g. a SAM-style
segmenter or an open VLM). Gemini runs in the cloud, so it is not needed for the required stack.

## 5. One-paragraph takeaway for the friend

The driver's architecture is sound and its joint signs/order match our measurements. Before it touches our arm it needs: (1) **no automatic torque-off**,
because this arm falls backward fast; (2) **enable-from-torque-on**, because the arm boots holding torque; (3) **goal = measured pose before T:210 on**;
(4) our **verified joint limits** instead of the URDF's; (5) the gripper open endpoint at **1.6**, not 1.08; (6) a check of DTR/RTS reset-on-open
(or use our Windows TCP bridge); (7) a measurement of whether T:102/T:210 send any reply. For the hackathon itself, the safe bet is
the provided SO-101 + RUA + Gemini, with the RoArm as an optional second act.
