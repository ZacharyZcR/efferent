# Universal Robots e-Series / URSim External Driver

`tools/drivers/ur_rtde_driver.py` connects Efferent to a Universal Robots e-Series arm or the official **URSim** offline simulator over the stdio JSONL v1 protocol ([driver-protocol.md](driver-protocol.md)) using [`ur_rtde`](https://sdurobotics.gitlab.io/ur_rtde/).

> **Status:** Arm motion tested against URSim 5.15.2 (UR5) in local CPU-only Docker, both directly (conformance) and model-driven through the `ur_arm` pack (`--pack ur`). The optional gripper has only been tested with mock RTDE interfaces. No physical robot or gripper has been tested.

## Built-in UR scene

The same pack runs on the built-in simulator without an external driver or URSim. The script supplies the person's utterances. A configured model still supplies tool calls.

```sh
cargo run --bin efferent -- run --pack ur --robot sim --script examples/demo-ur.json --no-approval
```

To override the defaults, pass `--sim-scene path.json` with a [scene file](architecture.md#built-in-scenes) such as this one.

```json
{
  "profile": "ur",
  "initial_q": [0, -1.5708, 1.5708, -1.5708, -1.5708, 0],
  "linear_mps": 0.1,
  "angular_rad_s": 0.5,
  "joint_rad_s": 0.3
}
```

The preset starts at the pack's home joints with the tool pointing down at `[-0.4, -0.2, 0.4]` m. The first three joint offsets map to XYZ at 0.25 m/rad. The last three form a rotation vector relative to home. Both commands interpolate all six angles together under the per-joint speed cap. `move_ee` also limits translation and wrist rotation speed. Cancellation freezes the interpolated joints immediately. The simulator rejects concurrent motion and reports the RTDE state fields below with an additional `joints` alias for `q`. Its mode values are fixed.

This mapping tests command sequencing, interruption and hold. It does not reproduce UR5e link geometry, controller IK, collision checks or stopping dynamics. The measurements below apply only to URSim.

## 1. Licensing and EULA boundary

- **URSim (`universalrobots/ursim_e-series`):** Official Docker Hub image (`linux/amd64`) published by Universal Robots. URSim is proprietary software governed by UR's own license terms; review them before use. This repository contains no URSim images, binaries or installation files; pull the official image directly from Docker Hub yourself.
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
# Interactive / scripted runtime with the UR pack
cargo run -- run --pack ur --robot ext \
  --driver-cmd "$HOME/.local/share/efferent-ur/bin/python tools/drivers/ur_rtde_driver.py --host 127.0.0.1 --disable-remote-check" \
  --provider openai --base-url ... --model ...

# Scripted stop / resume / redirect demo
cargo run -- run --pack ur --robot ext --driver-cmd "..." --script examples/demo-ur.json --no-approval

# Live conformance test (ignored in default `cargo test`)
cargo test --test ur_conformance -- --ignored --nocapture
```

### 2.4 Optional tool digital output

The default `--gripper none` opens no RTDE IO connection. It advertises only
`move_ee` and `move_j` and rejects `grip`. To opt in, append the following
flags **inside** the quoted `--driver-cmd` in §2.3.

```sh
--gripper tool-do --gripper-pin 0
```

Select Tool DO 0 (default) or 1. By default `close` sets the output high and
`open` sets it low. Add `--gripper-invert` to reverse the levels. The driver
does not change tool power, wiring modes or the initial output level.

With `tool-do`, the driver appends
`{"name":"grip","resumable":false,"result_key":"gripper"}` to the handshake.
The UR pack exposes `grip` only for drivers declaring it. It takes exactly
`{"action":"open"}` or `{"action":"close"}` and follows the same approval
and one-motion-per-reply rules as arm moves. The driver refuses concurrent
arm and gripper goals, including a second grip. The conformance probe
continues to move only the arm.

The driver issues one `RTDEIOInterface.setToolDigitalOut` write and waits for
a newer controller sample with a matching [digital output bit](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html)
(16 or 17). Both the goal result and `state.gripper` report the output as
`{"open":false,"holding":null}` for close. **This confirms only the controller
output.** There is no jaw sensor, motion completion signal or grasp detection.
A jaw may still be moving after the goal ends.

Cancel can discard a queued write. Once issued, a binary output has no
mid-stroke stop. Cancel returns the completed status if confirmed and an
error while confirmation is pending. A write failure or missing confirmation
within two seconds aborts the goal and blocks motion until driver restart:
`alive` and `start` then report it with `"fault": "fatal"`, and `recover`
refuses it.
Deadman and EOF abort active goals and discard queued writes. They retain
the arm stop and stillness checks. The driver never issues a reverse write on
stop. An in-flight write can still take effect.

Run the mock tests from the repository root. They exercise the driver and
pack without a controller. The URSim measurements below cover the arm only.

```sh
python3 -m unittest tools.drivers.test_ur_rtde_driver
cargo test --lib pack::ur_arm
cargo test --test ur_gripper
```

## 3. Protocol mapping

| Protocol op | UR `ur_rtde` mapping | Notes |
|---|---|---|
| `hello` | Startup capability & probe declaration | By default declares `commands: [{"name": "move_ee", "resumable": true}, {"name": "move_j", "resumable": true}]`, `observations: ["state"]`, and a live `probe` whose `start` target is selected relative to `getActualTCPPose()` by checking `isPoseWithinSafetyLimits` and `getInverseKinematicsHasSolution` over candidate Cartesian offsets (`±0.15 m` X/Y, `±0.12 m` Z), with `hold_pos: "/tcp/pos"`, `conflict: null`, `independent: null`, `brakes: false`. |
| `start` (`move_ee`) | `RTDEControlInterface.moveL(..., asynchronous=True)` | Accepts `args: {"pos": [x, y, z], "quat_xyzw": [x, y, z, w]}` (no arm selector). Checks `isPoseWithinSafetyLimits` and `getInverseKinematicsHasSolution` first; converts `quat_xyzw` to UR axis-angle rotation vector `[rx, ry, rz]`. Undeclared commands (including `grip` by default) return `{"error": "unsupported command: ..."}`. |
| `start` (`move_j`) | `RTDEControlInterface.moveJ(q, joint_speed, joint_accel, asynchronous=True)` | Accepts `args: {"q": [6 joint angles, rad]}`, each finite and within ±2π; checks `isJointsWithinSafetyLimits` first. Arrival is judged in joint space (every joint within 0.005 rad, TCP still); `pos_err_mm` stays `null`. Defaults: `--joint-speed 0.3` rad/s, `--joint-accel 0.8` rad/s². |
| `goal` | `getAsyncOperationProgress()` + `getActualTCPPose()` / `getActualTCPSpeed()` | Reports scalar `pos_err_mm`; a safety/controller stop (`robot_mode != 7` or `safety_mode not in {1, 2}`) ends the active goal `aborted` with the classified reason. Unknown IDs fail closed. |
| `cancel` | `stopL(stop_decel)` for `move_ee`, `stopJ(stop_joint_decel)` for `move_j`, + speed verification | Waits for the stop **and** polls `getActualTCPSpeed()` / `getActualQd()` until linear speed ≤ 2 mm/s, angular speed ≤ 0.01 rad/s and every joint ≤ 0.01 rad/s before replying `{"status": "canceled"}`. Fails closed if stillness is not confirmed within 2 s. The deadman and `stdin` EOF use the same stop. |
| `alive` | `isConnected()` + `robot_mode == 7` + `safety_mode in {1, 2}` | Resets the driver's deadman watchdog timer. Errors carry `fault`: `"recoverable"` for a protective stop (`safety_mode == 3`); `"fatal"` for every other safety mode (recovery mode, safeguard stops, system/robot emergency stop, violation, fault, …), `robot_mode != 7`, a lost RTDE link or a tripped deadman (`classify_fault`). |
| `recover` | Dashboard (`127.0.0.1:29999`) `unlockProtectiveStop()`, then `reuploadScript()` if the RTDE control script stopped | Declared with `capabilities.recover: true`. Clears only a protective stop and replies `ok` only once `alive` would pass again (waits up to 3 s); fatal faults are refused with `"fault": "fatal"`. If the dashboard is unreachable or refuses the unlock (UR requires 5 s after the stop), it replies with the error and the protective stop stays locked. |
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

### Scripted interrupt matrix

The [UR evaluation protocol](eval.md#ur-interrupt-matrix) runs on `--robot sim` and on a dedicated URSim instance. `efferent-eval --robot ext` refuses to home or run trials unless the driver declares `"simulated": true` in `hello.capabilities`. The UR driver declares it only when every address for `--host` is loopback (`127.0.0.0/8` or `::1`) and connects to a checked address. Never forward these ports to a physical controller.

After setup in §2, run the following from the repository root.

```sh
cargo run --bin efferent-eval -- --pack ur --robot ext --scripted --repeat 3 \
  --driver-cmd "$HOME/.local/share/efferent-ur/bin/python tools/drivers/ur_rtde_driver.py --host 127.0.0.1 --disable-remote-check" \
  --out "$(mktemp -d)"
```

One run on URSim 5.15.2 (UR5), `ur_rtde` 1.6.6, driver defaults, debug build. The evaluator interrupted the downward move after 0.5 s. Each confirmed cancellation was followed by five TCP samples over 1 s, before any new instruction.

| Kind | Passed | Hold ms p50 / p90 | Maximum sampled drift (mm) | Stale resends | Replan ms p50 / p90 |
|---|---:|---:|---:|---:|---:|
| stop | 3/3 | 215 / 226 | 0.00 | 0 | – |
| cancel | 3/3 | 215 / 216 | 0.00 | 0 | – |
| redirect | 3/3 | 215 / 216 | 0.00 | 0 | 0 / 0 |
| resume | 3/3 | 215 / 216 | 0.00 | 0 | 0 / 0 |
| **All** | **12/12** | **215 / 216** | **0.00** | **0** | **0 / 0** |

All 12 holds were confirmed (214–226 ms), with no invalid trials. Drift was zero at the driver's 0.01 mm position resolution. Each redirect reached the new target 5 cm above the stopped position. Each explicit resume reached the original target. The six follow-up starts took less than 1 ms each at the session's integer millisecond resolution. `--scripted` measures runtime latency only. It makes no model API calls and excludes speech processing.

### Model-driven `ur_arm` pack demo (`examples/demo-ur.json`)

`efferent run --pack ur --robot ext` with `deepseek-flash`, `--no-approval`, driver defaults, arm starting at the pack's `home` pose. One run:

| Step | Model call | Result |
|---|---|---|
| "move down 20 cm" | `state`, then `move_rel` `[0, 0, -0.2]` | `move_ee` to the computed absolute target |
| "stop" during the move | (runtime hold) | `stopL` confirmed, hold 215 ms |
| "continue" | `resume` | same target re-sent once by the explicit resume, reached |
| "go home" | `home` | `move_j` to the home joints |
| "don't, lift 5 cm instead" during `home` | (runtime hold), `state`, `move_rel` `[0, 0, 0.05]` | `stopJ` confirmed, hold 117 ms; new target reached; the cancelled home target was never sent again |

## 5. Known limits

- **Simulation only:** Tested against URSim 5.15.2, not on physical hardware. Real arms have joint compliance, payload inertia and brake engagement delays that are not modelled by URSim.
- **`ur_arm` pack bounds are for a UR5e:** `src/pack/ur_arm` (`--pack ur`) refuses Cartesian targets beyond 0.80 m from the base origin, within 0.15 m of the base axis or below z = 0.05 m, relative moves longer than 0.3 m, and joint targets beyond ±2π. Other UR models need their own constants. `move_rel` reads the TCP once when planned and becomes an absolute `move_ee` target, so `resume` continues to that same target.
- **Joint targets are not checked in Cartesian space:** for `move_j` (and `home`) the pack and driver check joint limits only; the TCP path is not a straight line and relies on the controller's own safety planes and tool limits. (`getForwardKinematics(q)` with an explicit `q` returned inconsistent poses on URSim 5.15.2 with `ur_rtde 1.6.6`, so the driver does not use it.)
- **No collision avoidance:** `move_ee` maps to `moveL` and `move_j` to `moveJ`, without planning around obstacles.
- **Safety confirmation on first URSim boot:** Fresh URSim containers require one manual click on **Confirm Safety Configuration** in PolyScope before `RTDEControlInterface` can sync.
- **Fault recovery not run on URSim:** the fault classification and `recover` path are covered by unit tests against mocked `ur_rtde` modules (`tools/drivers/test_ur_rtde_driver.py`), not yet against a protective stop triggered in URSim. A safeguard stop is classified as fatal even though it clears when the safeguard input resets: the driver cannot clear it remotely, so Efferent must be restarted after a person has checked the cell.
- **Peripheral limits:** Only the optional single Tool DO output in §2.4 is supported. No Robotiq RS-485/Modbus protocol or camera integration is provided.

## 6. Observed contract differences: Unitree G1-D vs Universal Robots (resolved in Contract v1)

Integrating URSim alongside G1-D surfaced concrete mismatches that shaped the generic `Driver` contract (`src/driver.rs`):

| Dimension | Unitree G1-D (Launcher / DDS / Built-in Sim) | Universal Robots e-Series (URSim / RTDE) | Resolution in Contract v1 |
|---|---|---|---|
| **Actuator topology** | Two named arms (`left`, `right`), two grippers, one mobile base. | One arm; no built-in gripper or mobile base (grippers are optional external tools). | **Done.** Removed `Robot` trait and core `Arm`/`Camera` references; drivers declare `CommandSpec` entries and `Pack::check_driver` rejects incompatible drivers upfront. |
| **Resource mutual exclusion** | Arms/grippers vs base (plus 0.5 s base brake window); two arms can move concurrently. | Single arm; only one trajectory runs at a time, no base mutex. | **Done.** Mutual exclusion stays in each driver (core runs one job serially); `conformance.rs` auto-skips conflict and concurrent-goal checks when `probe.conflict` / `probe.independent` are absent. |
| **Pose & workspace** | Base-frame `[x, y, z]` + `quat_xyzw`; rectangular counter box `WORKSPACE`. | Base-frame `[x, y, z]` + axis-angle `[rx, ry, rz]`; spherical reach + controller safety planes + IK check. | **Done.** `WORKSPACE` moved into `pack/g1d_supermarket`; each driver declares its own safe `probe.start` and `probe.hold_pos` JSON Pointer (`"/left/pos"` vs `"/tcp/pos"`). |
| **Motion primitives** | `move_ee`, `grip`, `drive` with fixed speeds. | `moveL` (Cartesian), `stopL`, configurable speed/accel/decel (`moveJ` optional). | **Done.** Unified under `Driver::start(command, args) -> goal_id` and `Action::Command` with `CommandSpec { name, resumable, result_key }`. |
| **Perception** | Simulator ground-truth `find` and head/wrist `image` / `snap` / `locate`. | Controller has no scene objects or cameras; perception is external. | **Done.** Separated into `Driver::observe(what, args)` plus defaulted `Driver::locate(object, &[Snapshot])`, declared in `capabilities.observations`. |
| **Safety / fault modes** | DDS writer conflict (`rt/lowcmd`), stale state, follow-error abort, stall. | PolyScope `robot_mode`, `safety_mode` (protective stop, safeguard stop, e-stop), Local vs Remote Control mode. | **Done (UR driver, built-in sim, external protocol).** `alive()` errors carry a `FaultKind`: a UR protective stop is recoverable through an operator-approved `recover` (`unlockProtectiveStop`), everything else is fatal for the session. The DDS and Isaac launcher drivers do not classify faults yet, so their errors keep the robot-loss rule. |
