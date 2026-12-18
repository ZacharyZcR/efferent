# Universal Robots e-Series / URSim External Driver

`tools/drivers/ur_rtde_driver.py` connects Efferent to a Universal Robots e-Series arm or the official **URSim** offline simulator over the stdio JSONL v1 protocol ([driver-protocol.md](driver-protocol.md)) using [`ur_rtde`](https://sdurobotics.gitlab.io/ur_rtde/).

> **Status:** Tested against URSim 5.15.2 (UR5) in local CPU-only Docker. **Not** run on a physical UR robot.

## 1. Licensing and EULA boundary

- **URSim (`universalrobots/ursim_e-series`):** Official Docker Hub image (`linux/amd64`) published by Universal Robots. URSim is proprietary Universal Robots software under UR's own license terms; review them before use. This repository contains no URSim images, binaries or installation files; pull the official image directly from Docker Hub yourself.
- **`ur_rtde`:** MIT-licensed C++/Python client library from SDU Robotics. Install it in a Python virtualenv outside this repository (for example `~/.local/share/efferent-ur/`).

## 2. Setup

### 2.1 Pull and start URSim (loopback only)

Bind all exposed ports to `127.0.0.1` so the simulator is never exposed on the LAN:

```sh
docker pull universalrobots/ursim_e-series:5.15

docker run -d --name efferent-ursim \
  -e ROBOT_MODEL=UR5 \
  -p 127.0.0.1:29999:29999 \
  -p 127.0.0.1:30001-30004:30001-30004 \
  -p 127.0.0.1:6080:6080 \
  universalrobots/ursim_e-series:5.15
```

1. **Power on and release brakes** (via the PolyScope GUI at `http://127.0.0.1:6080/vnc.html` or Dashboard port `127.0.0.1:29999`):
   ```sh
   printf 'power on\n' | nc -w 2 127.0.0.1 29999
   sleep 2
   printf 'brake release\n' | nc -w 2 127.0.0.1 29999
   ```
2. **Confirm the safety configuration once on first boot:** Open `http://127.0.0.1:6080/vnc.html` and click **Confirm Safety Configuration** in the startup dialog. Until safety is confirmed, `URControl` prepends an RTDE text message (`SafetySetup has not been confirmed yet, therefore no data will be send yet`) during port `30004` handshake, which prevents `ur_rtde`'s `RTDEControlInterface` from completing version synchronization.
   - On a physical robot, enable **Remote Control** on the Teach Pendant (`Settings → System → Remote Control` and switch the top-right badge from `Local` to `Remote`).
   - On URSim, you may either switch to `Remote` in PolyScope or pass `--disable-remote-check` to `ur_rtde_driver.py`.

When finished, stop and remove the container:

```sh
docker stop efferent-ursim && docker rm efferent-ursim
```

### 2.2 Install `ur_rtde` outside the repository

```sh
python3 -m venv ~/.local/share/efferent-ur
~/.local/share/efferent-ur/bin/pip install ur-rtde
```

### 2.3 Run Efferent or the live conformance test

```sh
# Interactive / scripted runtime via --robot ext
cargo run -- run --robot ext \
  --driver-cmd "$HOME/.local/share/efferent-ur/bin/python tools/drivers/ur_rtde_driver.py --host 127.0.0.1 --disable-remote-check" \
  --provider openai --base-url ... --model ...

# Live conformance test (ignored in default `cargo test`)
cargo test --test ur_conformance -- --ignored --nocapture
```

## 3. Protocol mapping

| Protocol op | UR `ur_rtde` mapping | Notes |
|---|---|---|
| `hello` | Startup capability & probe declaration | Declares `commands: [{"name": "move_ee", "resumable": true}]`, `observations: ["state"]`, and a live `probe` whose `start` target is selected relative to `getActualTCPPose()` by checking `isPoseWithinSafetyLimits` and `getInverseKinematicsHasSolution` over candidate Cartesian offsets (`±0.15 m` X/Y, `±0.12 m` Z), with `hold_pos: "/tcp/pos"`, `conflict: null`, `independent: null`, `brakes: false`. |
| `start` (`move_ee`) | `RTDEControlInterface.moveL(..., asynchronous=True)` | Accepts `args: {"pos": [x, y, z], "quat_xyzw": [x, y, z, w]}` (no arm selector). Checks `isPoseWithinSafetyLimits` and `getInverseKinematicsHasSolution` first; converts `quat_xyzw` to UR axis-angle rotation vector `[rx, ry, rz]`. Any other command (such as `grip`, `drive`) returns `{"error": "unsupported command: ..."}`. |
| `goal` | `getAsyncOperationProgress()` + `getActualTCPPose()` / `getActualTCPSpeed()` | Reports scalar `pos_err_mm` and detects safety/controller faults (`robot_mode != 7` or `safety_mode not in {1, 2}`). Unknown IDs fail closed. |
| `cancel` | `RTDEControlInterface.stopL(stop_decel)` + speed verification | Waits for `stopL` **and** polls `getActualTCPSpeed()` until linear speed ≤ 2 mm/s and angular speed ≤ 0.01 rad/s before replying `{"status": "canceled"}`. Fails closed if stillness is not confirmed within 2 s. |
| `alive` | `isConnected()` + `robot_mode == 7` + `safety_mode in {1, 2}` | Resets the driver's deadman watchdog timer. |
| `observe` (`state`) | `getActualTCPPose()`, `getActualTCPSpeed()`, `getActualQ()`, modes | Returns `data: {"tcp": {"pos", "quat_xyzw", "rotvec"}, "tcp_speed", "q", "robot_mode", "safety_mode"}`. Any other observation (such as `find`) returns `{"error": "unsupported observation: ..."}`. |

## 4. Measured results on URSim 5.15.2 (UR5)

Measured locally on a CPU-only Docker host (`universalrobots/ursim_e-series:5.15`, PolyScope `5.15.2.126676`, `ur_rtde 1.6.6`, `speed=0.15 m/s`, `accel=0.5 m/s²`, `stop_decel=2.0 m/s²`):

### Driver conformance (`tests/ur_conformance.rs`)

`conformance::run_driver_suite` runs directly on `Arc<ExtRobot>` using the live `capabilities.probe` emitted by `ur_rtde_driver.py` at `hello` (`2.66 s` total):

| Check | Result | Notes |
|---|---|---|
| `unknown_goal_fails_closed` | **PASS** | Unknown goal `goal` and `cancel` both return `Err`. |
| `unsupported_command_fails_closed` | **PASS** | Undeclared command (plus explicit checks on `grip`, `drive`, `observe("find")`) returns `"unsupported..."`. |
| `cancel_confirms_hold` | **PASS** | Cancels live `probe.start` `moveL` mid-flight and confirms final `"canceled"` status. |
| `cancel_hold_drift` | **PASS** | Reads `/tcp/pos` via `probe.hold_pos` JSON Pointer and verifies < 2 mm drift over 1 s after `cancel`. |
| `busy_or_braking_refuses_conflicts` | **SKIPPED** | Auto-skipped (`probe.conflict` is `None`: UR e-Series has no mobile base). |
| `cancel_by_id_does_not_affect_other_goals` | **SKIPPED** | Auto-skipped (`probe.independent` is `None`: single active `moveL` at a time). |

### Mid-motion cancel latency and post-stop drift (5 trials)

Arm moving linearly (`moveL`) at 80–84 mm/s before `cancel` (`stopL`, 2.0 m/s²); TCP speed and 1.0 s drift measured independently via `RTDEReceiveInterface`:

| Trial | Speed before cancel | Cancel confirm latency | Speed at return | 1.0 s post-stop drift |
|---:|---:|---:|---:|---:|
| 1 | 81.1 mm/s | 108.3 ms | 0.00 mm/s | 0.0000 mm |
| 2 | 83.0 mm/s | 126.0 ms | 0.00 mm/s | 0.0000 mm |
| 3 | 84.0 mm/s | 104.3 ms | 0.00 mm/s | 0.0000 mm |
| 4 | 80.0 mm/s | 99.3 ms | 0.00 mm/s | 0.0000 mm |
| 5 | 82.0 mm/s | 107.1 ms | 0.00 mm/s | 0.0000 mm |
| **Summary** | **80–84 mm/s** | **min 99.3 / p50 107.1 / max 126.0 ms** | **0.00 mm/s** | **0.0000 mm** |

### Deadman switch (`deadman_ms = 500`, verified via independent `RTDEReceiveInterface`)

| Scenario | Speed before fault | Time until URSim TCP speed ≤ 2 mm/s | Post-fault state |
|---|---:|---:|---|
| Runtime killed (`SIGKILL`) mid-motion | 64.2 mm/s | **78.5 ms** (< 500 ms) | `stdin` EOF triggered `stopL` immediately; TCP held at `0.00 mm/s`. |
| Runtime stalled (silent `stdin`, no EOF) | 49.6 mm/s | **670.3 ms** (`500 ms` timeout + ~170 ms `stopL` decel) | Driver latched `deadman tripped`; subsequent `alive` returned error. |

## 5. Known limits

- **Simulation only:** Tested against URSim 5.15.2, not on physical hardware. Real arms have joint compliance, payload inertia and brake engagement delays that are not modelled by URSim.
- **No UR task pack yet:** Efferent's current reference pack (`pack/g1d_supermarket`) defines G1-D dual-arm supermarket skills and workspace bounds; UR currently exercises the driver contract directly (`--robot ext` / `ur_conformance`).
- **Linear moves only:** `move_ee` maps to `moveL` without collision avoidance or joint-space (`moveJ`) planning.
- **Safety confirmation on first URSim boot:** Fresh URSim containers require one manual click on **Confirm Safety Configuration** in PolyScope before `RTDEControlInterface` can sync.
- **No built-in gripper or camera:** Tool/gripper control (e.g. Robotiq over RS-485/Modbus or Tool IO) and external vision cameras are not part of the base UR RTDE driver.

## 6. Observed contract differences: Unitree G1-D vs Universal Robots (resolved in Contract v1)

Integrating URSim alongside G1-D surfaced concrete mismatches that shaped the generic `Driver` contract (`src/driver.rs`):

| Dimension | Unitree G1-D (Launcher / DDS / Built-in Sim) | Universal Robots e-Series (URSim / RTDE) | Resolution in Contract v1 |
|---|---|---|---|
| **Actuator topology** | Two named arms (`left`, `right`), two grippers, one mobile base. | One arm; no built-in gripper or mobile base (grippers are optional external tools). | **Done.** Removed `Robot` trait and core `Arm`/`Camera` references; drivers declare `CommandSpec` entries and `Pack::check_driver` rejects incompatible drivers upfront. |
| **Resource mutual exclusion** | Arms/grippers vs base (plus 0.5 s base brake window); two arms can move concurrently. | Single arm; only one trajectory runs at a time, no base mutex. | **Done.** Mutual exclusion stays in each driver (core runs one job serially); `conformance.rs` auto-skips conflict and concurrent-goal checks when `probe.conflict` / `probe.independent` are absent. |
| **Pose & workspace** | Base-frame `[x, y, z]` + `quat_xyzw`; rectangular counter box `WORKSPACE`. | Base-frame `[x, y, z]` + axis-angle `[rx, ry, rz]`; spherical reach + controller safety planes + IK check. | **Done.** `WORKSPACE` moved into `pack/g1d_supermarket`; each driver declares its own safe `probe.start` and `probe.hold_pos` JSON Pointer (`"/left/pos"` vs `"/tcp/pos"`). |
| **Motion primitives** | `move_ee`, `grip`, `drive` with fixed speeds. | `moveL` (Cartesian), `stopL`, configurable speed/accel/decel (`moveJ` optional). | **Done.** Unified under `Driver::start(command, args) -> goal_id` and `Action::Command` with `CommandSpec { name, resumable, result_key }`. |
| **Perception** | Simulator ground-truth `find` and head/wrist `image` / `snap` / `locate`. | Controller has no scene objects or cameras; perception is external. | **Done.** Separated into `Driver::observe(what, args)` plus defaulted `Driver::locate(object, &[Snapshot])`, declared in `capabilities.observations`. |
| **Safety / fault modes** | DDS writer conflict (`rt/lowcmd`), stale state, follow-error abort, stall. | PolyScope `robot_mode`, `safety_mode` (protective stop, safeguard stop, e-stop), Local vs Remote Control mode. | **Open.** Today both `alive()` and `goal()` fail closed on error; distinguishing recoverable protective stops from fatal disconnects is left for future hardware work. |
