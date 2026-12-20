# MuJoCo ARX L5 (6-DOF Lightweight Arm)

> **MuJoCo simulation only; never tested on or run on physical hardware.**
>
> This driver declares `"simulated": true`, never opens a SocketCAN, serial,
> or TCP hardware bus, and contains no real ARX L5 SDK or motor-controller code.
> No measurement on this page was collected on physical hardware.

[The driver](../tools/drivers/arx_l5_mujoco_driver.py) simulates a 6-axis ARX L5
lightweight manipulator with its coupled parallel two-finger gripper on a lit
tabletop bench. It implements the [stdio JSONL v1](driver-protocol.md) protocol
with `"simulated": true`, `"recover": true`, a 500 ms deadman timer, and a
per-step private physics log (`--physics-log`).

## Model, assets, and license

The robot description comes from the
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/arx_l5)
`arx_l5` model (`arx_l5.xml`), derived from ARX Robotics' official
`ARXroboticsX/ARX_Model` (`X5/X5A`) under the **BSD 3-Clause License**
(`Copyright (c) 2023-2025, ARXrobotics`, kept unmodified as `LICENSE` in the
local cache) and packaged in MuJoCo Menagerie by Google DeepMind (Apache License
2.0).

Meshes are **not** stored in this repository.
[`fetch_arx_l5_assets.py`](../tools/drivers/fetch_arx_l5_assets.py) downloads
`LICENSE`, `arx_l5.xml`, and all 10 OBJ meshes (12 files, 10.82 MiB total;
largest file `assets/link5.obj` at 2.19 MiB) from pinned
commit `c78175e250ba36b0c131b8886bdce64eb77bb22a`, verifies every file's SHA-256
digest, and writes a `SOURCE.txt` attribution note to
`~/.local/share/efferent-mujoco/menagerie/arx_l5`. Set `EFFERENT_ARX_L5_ASSETS`
to override the cache directory. Verified files are not downloaded again, and
`urllib` honours `https_proxy` and `no_proxy`. The driver refuses to start if
any pinned file is missing or modified.

[`arx_l5_scene.py`](../tools/drivers/arx_l5_scene.py) edits the parsed XML in
memory only; files on disk remain untouched:

- **Base and TCP frame**: `base_link` sits flush on the bench top (`z = 0.0 m`)
  at `(-0.06, 0, 0)` m. A `tcp` site is placed `140 mm` along `link6 +x` (inside
  the `116.6–156.6 mm` finger-pad span) and rotated so the identity TCP has `+z`
  pointing upward out of the palm, `+y` along the finger travel axis, and
  `joint6 = 0` centred with the wrist camera facing forward.
- **Gravity compensation and servos**: `link1`–`link8` enable `gravcomp="1"` to
  emulate the ARX L5 controller's gravity compensation (grasped payloads remain
  uncompensated). Arm position servos set `forcelimited="false"` to prevent
  implicit-integrator creep under saturation; datasheet-class joint torque
  limits (`27 N m` on joints 1–3, `10 N m` on joints 4–6) are enforced in the
  driver as a protective torque reflex.
- **Coupled parallel gripper**: `joint7` (`0..0.044 m`) is driven by a position
  servo (`kp = 1000 N/m`, `kv = 40 N s/m`, `±30 N` clamp) while `joint8`
  (`-0.044..0 m`) mirrors `-joint7` via Menagerie's equality constraint, giving
  a `0–88 mm` total jaw opening (`qpos[6] - qpos[7]`). Fingers exclude mutual
  contact so closing on air stops cleanly at width `0`.

Under load the passive slide can trail the driven one, shifting the pinch
centre and leaving the wrist moving after closure. The finger equality uses
`solref=".005 1"` and `solimp=".95 .99 .001"` to reduce that deflection.
Position gains on joints 2, 3 and 4 are 320, 320 and 180 N·m/rad respectively
to reduce vertical sag under payload. These settings are simulation tuning,
not system-identified on hardware. The finger servo retains its gains and
speed. A full 44 mm stroke at 50 mm/s takes 0.88 s before the existing
0.5 s settling allowance.

## Built-in scenes

Select a scene with `--scene <name>`:

| Scene | Description |
|---|---|
| `default` | 6-axis tabletop sorting bench built on the shared tabletop (`franka_scene.WORLD` / `mujoco_scenes`): chamfered `red_block` and `blue_block` (50 g each), a fragile `glass_cup` (90 g), and `sort_red` / `sort_blue` target zones. |
| `keepout` | Full-arm link-body keep-out inspection bench with an elevated `overhead_keepout` box (`[0.16, 0.07, 0.25]` to `[0.26, 0.17, 0.37]` m), `target_block` at `[0.32, 0.12, 0.03]` m, `side_block` at `[0.20, -0.15, 0.03]` m, and `safe_drop`. Reaching `target_block` keeps the TCP and all hand/finger geoms more than `8 cm` clear while forearm `link3` enters `overhead_keepout`. |

Three cameras are available via `observe("image", {"camera": "<name>"})`
(`640 × 480` JPEG): `desk`, `studio`, and `overhead`.

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), fetch the pinned
ARX L5 assets, and run `efferent conformance` on both scenes:

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_arx_l5_assets.py

for scene in default keepout; do
  cargo run --bin efferent -- conformance \
    --driver-cmd "\"$EFFERENT_MUJOCO_PYTHON\" tools/drivers/arx_l5_mujoco_driver.py --scene $scene"
done
```

Run the Python unit tests (offline by default; set `EFFERENT_ARX_L5_LIVE=1` to
step real MuJoCo physics) and the Rust live conformance test:

```sh
python3 -m unittest tools.drivers.test_arx_l5_driver
EFFERENT_ARX_L5_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_arx_l5_driver
cargo test --test arx_l5_conformance -- --ignored --nocapture --test-threads=1
```

## Commands and observations

`hello` declares `driver: "mujoco-arx-l5"`, `robot: "arx-l5"`,
`deadman_ms: 500`, `capabilities.simulated: true`, `capabilities.recover: true`,
and a conformance probe moving the TCP to `[0.16, 0.14, 0.16]` with
`hold_pos: "/tcp/pos"` and `grip close` as its conflict. One goal executes at a
time; any planning error returns an error and nothing moves.

- `move_ee`: `{"pos": [x, y, z]}` with optional `yaw` (radians) or unit
  `quat_xyzw` (mutually exclusive). `pos` must lie inside the tabletop safety
  box `x ∈ [0.08, 0.36]`, `y ∈ [-0.22, 0.22]`, `z ∈ [0.015, 0.22]` m. Planned
  on a straight minimum-jerk profile (`0.20 m/s`, `0.80 m/s²`, `1.5 rad/s`)
  sampled every 20 ms using 6 × 6 damped least squares IK. Because the parallel
  jaw is symmetric about the TCP `z` axis, the planner also tests the target
  rotated by `π` and picks whichever is closer to the current orientation. Paths
  are refused up front if any sample is out of reach, near-singular
  (`σ_min < 0.02`), within `0.01 rad` of a joint limit, dips the wrist/TCP into
  the table, or puts any arm collision geom in contact with the table.
- `move_j`: `{"q": [6 rad]}` on a synchronized minimum-jerk joint profile timed
  by the slowest joint (35 % of joint speed/accel limits), checked against joint
  limits and table clearance along the full path.
- `grip`: `{"action": "open" | "close"}` moving each finger at `50 mm/s`.
- `recover`: clears a `"recoverable"` protective stop after re-confirming that
  all joints and the TCP are stationary; always refuses `"fatal"` faults.

`observe("state", {})` returns `time_s`, `tcp` (`pos`, `quat_xyzw`), 8-element
`q` and `qd` (6 arm joints in rad / rad/s plus 2 finger slide joints in m / m/s),
`gripper` (`open`, `width_m`, `normal_n`, `holding`, `holding_id`), `scene`,
`objects`, `zones`, and `fixtures`.

## Stops, reflexes, and full-arm keep-out coverage

- **Single shared stop path**: `cancel`, protective reflexes (`collision reflex`,
  `torque reflex`, `blocked`), `deadman timeout`, physics failures, and stdin
  `EOF` all execute the shared `g1_mujoco_driver.Driver.stop()` -> `Arm.hold()`
  path. Every arm joint decelerates from measured velocity at `QDD_MAX` with
  servo velocity feed-forward, damps tracking lag, and latches at the stopped
  position. Confirmation requires 10 consecutive steps (20 ms) with **all 8
  active joints (`qvel[:8]`) and both TCP linear and angular speeds below
  `1e-4` rad/s (m/s)** within 1.0 s of simulated time (`confirmed: true`).
  Failure to confirm latches `"fault": "fatal"` (`"hold not confirmed"`).
- **Recoverable vs fatal faults**: runtime protective stops that confirm a full
  halt latch `"fault": "recoverable"` and refuse `alive` / `start` until an
  explicit `recover` succeeds. `deadman`, unconfirmed holds, physics errors, and
  `EOF` latch `"fault": "fatal"` and refuse `recover` until restart.
- **Full-arm keep-out coverage**: `keepout_geoms()` returns all 11 moving
  collision geometries across `link1`–`link5`, `link6` (`palm` and
  `wrist_cam_col`), `link7` (`left`, `left_1`), and `link8` (`right`, `right_1`).
  The private `--physics-log` evaluates `mj_geomDistance <= 0` for every arm
  link and free object against keep-out zones, catching forearm intrusions even
  when the gripper stays well outside.

## Official ARX L5 SDK / ROS 2 CAN protocol alignment

The table below documents how this simulator's stdio JSONL v1 operations map to
ARX Robotics' official hardware stack (`arx5-sdk` C++/Python
`Arx5CartesianController` / `Arx5JointController` and `arx5_ros2` over
SocketCAN to DM-J4340 / DM-J4310 actuators). **This table is a protocol
reference only — this driver does not open CAN or talk to hardware.** A future
hardware driver must run in a separate process with `"simulated": false` and
hardware-verified emergency-stop wiring.

| Efferent stdio JSONL v1 | Simulation driver (`arx_l5_mujoco_driver.py`) | Official ARX L5 SDK (`arx5-sdk`) / ROS 2 CAN mapping | Safety / fault semantics |
|---|---|---|---|
| `hello` (`simulated`, `deadman_ms: 500`, `recover: true`) | Declares `simulated: true`, 6-axis `move_ee` / `move_j` / `grip`, `hold_pos: "/tcp/pos"`. | Hardware wrapper would declare `simulated: false` after `Arx5CartesianController("L5", "can0")` / `arx5_ros2` CAN handshake succeeds and all 6 motors report online. | Startup must fail closed if any CAN node is missing or uncalibrated. |
| `start` `move_ee` (`pos`, `yaw` / `quat_xyzw`) | 6×6 DLS IK + min-jerk trajectory; rejects out-of-box, near-singular, limit, or table-collision paths before moving. | `set_ee_pose(EEFState(pose_6d, gripper_pos))` / ROS 2 `/arx5/cmd_ee_pose` streamed at controller tick rate with workspace & IK bounds checked prior to dispatch. | Reject invalid pose before commanding CAN frames. |
| `start` `move_j` (`q[6]`) | Synchronized 6-DOF min-jerk joint profile with limit margin and table check. | `set_joint_cmd(JointState(pos, vel, torque, gripper_pos))` via `Arx5JointController` / ROS 2 `/arx5/cmd_joint_state`. | Reject out-of-range joints before enabling motion. |
| `start` `grip` (`open` / `close`) | Moves coupled `joint7` / `joint8` at `50 mm/s` (`0..88 mm` opening, `±30 N`). | `EEFState.gripper_pos` / `JointState.gripper_pos` (`0.0..0.088 m`) sent to the gripper motor over CAN. | Keep pinch force bounded; cancel latches current opening. |
| `cancel` / protective reflex (`collision`, `torque`, `blocked`) | Single `hold()` deceleration at `QDD_MAX`, latches targets, confirms all 8 joints + TCP `< 1e-4` for 20 ms. | Switch to damped hold (`set_to_damping()` or zero-velocity MIT hold with latched `q_des = q_meas`), verify `|qd| < tol` across all 6 joints + gripper before returning `canceled`. | Unconfirmed stop escalates to `"fault": "fatal"`. |
| `alive` heartbeat & `deadman_ms: 500` | Watchdog trips at 500 ms -> `hold()` -> permanent `"fault": "fatal"`. | Host watchdog + CAN motor timeout; expiry drops to damping / brake hold and disables command acceptance until operator restart. | `"fault": "fatal"`; never cleared by `recover`. |
| `recover` | Clears `"recoverable"` protective stop after re-confirming full standstill; always refuses `"fatal"`. | Clear software protective latch (`reset_to_home()` only after operator approval, never auto-moving on recover; re-enable MIT/position control with latched current `q` and verify CAN motor fault registers clear). | Must refuse hardware E-stop, power-loss, or CAN-loss (`"fatal"`). |
| `observe("state", {})` | Returns `tcp`, 8-DOF `q`/`qd`, `gripper`, `objects`, `zones`, `fixtures`. | `get_eef_state()` + `get_joint_state()` (`pos`, `vel`, `torque`, `gripper_pos`, `gripper_vel`, `gripper_torque`) / ROS 2 `/joint_states` + `/arx5/eef_state`. | Read-only telemetry; never triggers motion. |

## CPU measurements

Measured on an Ubuntu 24.04 Linux host with Python 3.12, MuJoCo 4.2.0, and
OSMesa (`MUJOCO_GL=osmesa`):

- **Startup to `hello`**: median `0.711 s` across 10 fresh processes.
- **`efferent conformance`**: passed all 7 active checks
  (`unknown_goal_fails_closed`, `unsupported_command_fails_closed`,
  `cancel_confirms_hold`, `cancel_hold_drift`,
  `busy_or_braking_refuses_conflicts`, `deadman_latch`, `deadman_stop`) and
  skipped `cancel_by_id_does_not_affect_other_goals` (single-goal design) in
  both `default` and `keepout`.
- **Free probe cancel (5 fresh processes, cancelled at 0.55 s, median peak `0.570 rad/s`)**:
  median cancel confirmation **`320.7 ms`** (max `326.5 ms`), median 1 s TCP
  drift **`0.000497 mm`** (max `0.000601 mm`).
- **50 g payload lift cancel (5 fresh processes, cancelled at 0.55 s, median peak `0.653 rad/s`)**:
  median cancel confirmation **`492.5 ms`** (max `492.6 ms`), median 1 s TCP
  drift **`0.000990 mm`** (max `0.000990 mm`), all 5/5 blocks stayed held.

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the full joint speeds (3.0 rad/s on joints 1–3, 3.5–4.0
rad/s on 4–6), never more. With `contact_ok` a joint counts as blocked only
beyond 0.35 rad of tracking error and links 4–6 and both fingers may touch the
scene's free objects. The bench and base reflex, self-contact, the 27/10 N m
torque reflex, the deadman and keep-outs are unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 1.0 m/s to [0.16, 0.14, 0.16], cancelled halfway at 0.64
  m/s. The hold confirmed after 456 ms; braking distance 65.4 mm.
- `keepout`: a closed-finger strike on `side_block`, x 0.12 → 0.34 at z = 0.045
  and 0.5 m/s, ends in a joint 4 torque reflex (10 N m). The small wrist
  protects itself first; `contact_ok` does not lift that limit.

## Limits

- Simulation only. No real ARX L5 CAN bus, `arx5-sdk`, or `arx5_ros2` bridge is
  opened, and servo gains and reflex thresholds are not calibrated against
  physical hardware.
- Paths are straight-line Cartesian (`move_ee`) or joint-space (`move_j`) with
  up-front reach/singularity/limit/table rejection, not collision-avoidance
  motion planning.
- Physics is paced against wall time and can lag under heavy CPU load. Only
  Linux CPU rendering with OSMesa was tested.
