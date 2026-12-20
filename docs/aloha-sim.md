# MuJoCo ALOHA 2 (Bimanual ViperX 300 6DOF)

**MuJoCo simulation only; never run on physical hardware.** The driver has never
been tested on physical hardware, declares `"simulated": true`, imports no
Interbotix, Trossen or LeRobot SDK, and opens no CAN, serial, USB or network
connection to a robot. Its only I/O is the [stdio JSONL v1](driver-protocol.md)
protocol and an optional private physics log. No measurement on this page was
collected on physical hardware.

[The driver](../tools/drivers/aloha_mujoco_driver.py) simulates the ALOHA 2
bimanual workcell: two ViperX 300 6DOF follower arms with ALOHA 2 parallel
grippers, mounted on the aluminium frame and table of the ALOHA 2 kit. It
reuses the [G1 bimanual driver](g1-sim.md) stack instead of duplicating it:
the protocol `Driver` (stop, deadman, faults, recover), the single confirmed
`hold()` stop path, the Cartesian planner, observations and the physics log
come from `g1_mujoco_driver.py`, `serve` from `mujoco_driver.py`, and scene
objects and zones from `mujoco_scenes.py`. The ALOHA module adds only the
6-DOF arm model, servo friction compensation and the workcell clearance checks.

## Model, assets, and license

The robot and workcell come from the
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/aloha)
`aloha` model at pinned commit `c78175e250ba36b0c131b8886bdce64eb77bb22a`.
The only license file in that directory is `aloha/LICENSE`:
**BSD 3-Clause License, Copyright (c) 2023, Trossen Robotics**. Menagerie's
top-level `LICENSE` lists the `aloha/` directory under the same BSD 3-Clause
text. Menagerie derived the model from its `trossen_vx300s` ViperX 300 6DOF
model and system-identified the actuator gains, torque limits, damping,
armature and friction against real follower arms (see the Menagerie
`aloha/README.md`).

Meshes and textures are **not** stored in this repository.
[`fetch_aloha_assets.py`](../tools/drivers/fetch_aloha_assets.py) downloads 29
files from the pinned commit (`LICENSE`, `aloha.xml`, `scene.xml`,
`joint_position_actuators.xml`, 24 meshes and 1 table texture; 13,533,382 bytes
in total, largest file `assets/vx300s_7_gripper_wrist_mount.stl` at 2,314,484
bytes), checks every file against its pinned SHA-256 digest, and writes the
upstream `LICENSE` unmodified plus a `SOURCE.txt` attribution note to
`~/.local/share/efferent-mujoco/menagerie/aloha`. Set `EFFERENT_ALOHA_ASSETS` to
override the cache directory. Verified files are not downloaded again, and
`urllib` honours `https_proxy` / `no_proxy`. The driver refuses to start if any
pinned file is missing or modified.

[`aloha_scene.py`](../tools/drivers/aloha_scene.py) edits the parsed XML in
memory only; files on disk remain untouched:

- The `<include>`s of `aloha.xml` are resolved in memory: the actuators of
  `joint_position_actuators.xml` are inlined unchanged and the keyframe file is
  not loaded (the driver solves its own home pose).
- Gravity compensation on every arm and finger link; grasped payloads keep
  their full weight.
- A `left/tcp` / `right/tcp` site at Menagerie's own `gripper` site position
  (130 mm along `gripper_link`), rotated so that the identity orientation is a
  top-down grasp with the fingers closing along world y.
- Every collision geom is named (`left/wrist_link_col`, …).
- From `scene.xml` the aluminium frame (collidable, as in Menagerie), the table
  and its texture, and the `overhead_cam` and `worms_eye_cam` cameras are kept;
  Menagerie's floor, skybox and lights are replaced by studio lighting, and the
  `teleoperator_pov` / `collaborator_pov` cameras by `studio` and `desk`.

World frame is Menagerie's: the table top is `z = 0`, the left arm base sits at
`x = -0.469` m and the right arm base at `x = +0.469` m facing it.

## Built-in scenes

Select a scene with `--scene <name>`:

| Scene | Description |
|---|---|
| `default` | Bimanual sorting: `left_block` (red) and `right_block` (blue), 36 × 36 × 50 mm, 50 g; each arm places its own block into its own bin (`left_bin`, `right_bin`). |
| `bimanual_handover` | The left arm picks `parcel` from `left_pick`, sets it down in the centre `handover` zone, and the right arm carries it on to `right_target`. |

Six cameras are available via `observe("image", {"camera": "<name>"})`
(`640 × 480` JPEG): `desk`, `studio`, and the four ALOHA 2 hardware cameras
kept from Menagerie: `overhead_cam`, `worms_eye_cam`, `wrist_cam_left`,
`wrist_cam_right`.

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), fetch the pinned
assets, and run `efferent conformance` on both scenes:

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_aloha_assets.py

for scene in default bimanual_handover; do
  cargo run --bin efferent -- conformance \
    --driver-cmd "\"$EFFERENT_MUJOCO_PYTHON\" tools/drivers/aloha_mujoco_driver.py --scene $scene"
done
```

Run the Python unit tests (offline by default; set `EFFERENT_ALOHA_LIVE=1` to
step real MuJoCo physics in both scenes) and the Rust live conformance tests:

```sh
python3 -m unittest tools.drivers.test_aloha_driver
EFFERENT_ALOHA_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_aloha_driver
cargo test --test aloha_conformance -- --ignored --nocapture --test-threads=1
```

## Commands and observations

`hello` declares `driver: "mujoco-aloha"`, `robot: "aloha-2-vx300s-bimanual"`,
`deadman_ms: 500`, `capabilities.simulated: true`, `capabilities.recover: true`,
commands `move_ee`, `move_j`, `grip`, and a conformance probe moving the left
arm to `[-0.06, 0.12, 0.16]` with `hold_pos: "/left/tcp/pos"` and a left-gripper
`close` as its conflict. One goal executes at a time; planning failures return
an error without moving.

- `move_ee`: `{"arm": "left"|"right", "pos": [x, y, z]}` with optional `yaw`
  (radians) or unit `quat_xyzw` (mutually exclusive). `pos` must lie inside the
  safety box `x ∈ [-0.36, 0.36]`, `y ∈ [-0.20, 0.30]`, `z ∈ [0.015, 0.30]` m.
  Planned on a minimum-jerk profile (`0.20 m/s`, `0.80 m/s²`, `1.5 rad/s`)
  sampled every 20 ms with 6 × 6 damped least squares IK. The path is rejected
  up front if any sample is unreachable, near-singular (`σ_min < 0.02`), within
  `0.01 rad` of a joint limit, or brings any link from the upper arm outward
  within 2 mm of the table or the ALOHA frame, the gripper or forearm within
  2 mm of its own base or shoulder, or any geom of one arm within 2 mm of the
  other arm.
- `move_j`: `{"arm": "left"|"right", "q": [6 rad]}` or
  `{"arm": "both", "q": [12 rad]}` (left 6 then right 6, joint order `waist`,
  `shoulder`, `elbow`, `forearm_roll`, `wrist_angle`, `wrist_rotate`) on a
  synchronized minimum-jerk profile with the same checks.
- `grip`: `{"arm": "left"|"right", "action": "open"|"close"}` at 40 mm/s per
  finger. `open` drives each finger to 37 mm from the rail centre (Menagerie's
  software limit, 58 mm pad gap); `close` drives it to 8.4 mm, where the pads
  meet, and succeeds early once an object is held between both pads.
- `recover`: clears a recoverable protective stop after a confirmed hold;
  always refuses fatal faults (deadman, unconfirmed hold, physics failure, EOF).

`observe("state", {})` returns `time_s`, `scene`, per-arm `left` / `right`
objects (`tcp`, 8-element `q`/`qd`: 6 arm joints then both fingers, `gripper`
with `width_m` pad gap, `holding`, `holding_id`), full 16-DOF `q`/`qd` (left
arm 6, right arm 6, left fingers 2, right fingers 2), `objects`, `zones`, and an
empty `fixtures` list.

### Servo model

Menagerie's system-identified joints have large viscous damping (for example
`20 N m s/rad` on the shoulder) and dry friction (`2.0 N m` shoulder,
`1.15 N m` elbow) against position gains of `kp = 37–265`. Driving them with a
bare position setpoint leaves both a speed-proportional lag and a friction
deadband of several millimetres at the TCP. The driver therefore adds, per
joint, a velocity feed-forward `(damping + kv) / kp · q̇`, a Coulomb friction
feed-forward `frictionloss / kp · tanh(e / 2 mrad)`, and a clamped integral
term (`40 /s`, at most twice the friction offset). Measured final TCP errors
are 0.1–0.3 mm. The tracking reflex compares the measured joints against the
planned reference, not against the feed-forward command.

After a loaded lift, a short correction can leave the shoulder and elbow
creeping even with submillimetre TCP error. Both arms use
`solreffriction=".012 1"` on these two joints to shorten the dry-friction
constraint response. This solver setting is simulation tuning, not
system-identified on hardware. The friction magnitudes, damping and actuator
gains retain their Menagerie values.

## Stops, reflexes, and keep-out coverage

- **Single shared stop path**: `cancel`, protective reflexes, `deadman timeout`,
  physics exceptions and stdin EOF all run the one `G1Robot.hold()` routine
  through the shared G1 `Driver`. Both arms decelerate from measured speed at
  the acceleration limits, latch their servos, and must keep **all 12 arm
  joints, all 4 finger joints and both TCPs below `1e-4` rad/s (m/s)** for 10
  consecutive steps (20 ms) within 1.0 s of simulated time. Failure latches a
  permanent `"fault": "fatal"` (`"hold not confirmed"`). Because MuJoCo's
  `frictionloss` is a soft constraint, a load carried by friction makes a joint
  creep; when `hold()` latches the servos, the ALOHA robot preloads them with
  the static holding torque of the moment (gravity of a grasped payload and
  contact forces) so the arm rests on the latched position.
- **Reflexes** (recoverable after a confirmed hold): contact of any arm geom
  with the table, the frame or the other arm, or of any link other than the
  gripper with an object; actuator
  force at 95 % of the system-identified force range (`torque reflex`); any
  joint more than `0.12 rad` behind its reference (`blocked`); a motion that
  does not settle within 0.5 s of its planned end.
- **Full keep-out coverage**: `keepout_geoms()` returns every collision geom of
  both arms, from `base_link` to both fingers. The `--physics-log` check
  `mj_geomDistance <= 0` against each keep-out zone covers all of them and the
  free objects, so a forearm or elbow entering a zone is reported even when
  both grippers and TCPs stay outside it (tested for both upper forearms, with
  an empty-bench zone as control).

## Official ALOHA software: command mapping

This table is documentation only: none of these SDKs is imported or called.
Names were checked on 2026-12-19 against the Trossen ALOHA repository
([`aloha/robot_utils.py`](https://github.com/Interbotix/aloha/blob/main/aloha/robot_utils.py),
[`aloha/constants.py`](https://github.com/Interbotix/aloha/blob/main/aloha/constants.py))
and the
[Interbotix X-series Python API docs](https://docs.trossenrobotics.com/interbotix_xsarms_docs/python_ros_interface.html).

| Efferent (this simulator) | ALOHA / Interbotix hardware software | Notes |
|---|---|---|
| `move_j {"arm", "q": [6]}` / `{"arm": "both", "q": [12]}` | `move_arms(bot_list, target_pose_list, moving_time)`; per arm `bot.arm.set_joint_positions(...)` | Same joint order (`JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate']`). |
| `move_ee {"arm", "pos", "yaw"\|"quat_xyzw"}` | `bot.arm.set_ee_pose_components` (x, y, z, roll, pitch, yaw) or `set_ee_pose_matrix` (T_sd) | Interbotix poses are in each arm's own base frame; this simulator uses one world frame for both TCPs. |
| `grip {"arm", "action"}` | `move_grippers(bot_list, target_pose_list, moving_time)`; `JointSingleCommand(name='gripper')` published on `bot.gripper.core.pub_single` | Follower gripper runs in `current_based_position` mode; `FOLLOWER_GRIPPER_JOINT_OPEN = 1.6214`, `FOLLOWER_GRIPPER_JOINT_CLOSE = 0.6197` are servo angles, while this simulator commands finger travel in metres (0.037 open, 0.0084 closed). |
| `cancel` (confirmed hold) | No stop call found in `robot_utils.py` | `torque_off(bot)` (`robot_torque_enable('group', 'arm', False)`) removes holding torque and is **not** a stop. An emergency stop of real hardware belongs to the physical installation and is out of scope here. |
| 500 ms deadman | No equivalent found in `robot_utils.py` | — |
| `recover` | `bot.core.robot_reboot_motors('single', 'gripper', True)` then `torque_on(bot)` | Reboot clears a Dynamixel hardware error on real servos; this simulator only clears a recoverable protective stop after a confirmed hold. |
| home pose (driver start) | `sleep_arms(bot_list, moving_time, home_first)`; `START_ARM_POSE` | `START_ARM_POSE` holds 16 values, 8 per arm (6 joints and 2 finger values) as in Menagerie's keyframe; this simulator solves its own top-down home instead. |
| `observe("state")` | `/follower_{side}/joint_states` | Simulator `q` order is left arm 6, right arm 6, left fingers 2, right fingers 2. |
| `observe("image")` cameras | `cam_high`, `cam_low`, `cam_left_wrist`, `cam_right_wrist` | Correspond by placement to `overhead_cam`, `worms_eye_cam`, `wrist_cam_left`, `wrist_cam_right`. The ALOHA code steps at `DT = 0.02` (50 FPS); the simulator steps physics at 2 ms and samples paths every 20 ms. |

LeRobot: the current `main` branch of `huggingface/lerobot` has no ALOHA robot
class under `src/lerobot/robots/` (checked 2026-12-19), so no LeRobot mapping
is given. Its generic robot interface is `connect()`, `get_observation()` and
`send_action(action)`.

## CPU measurements

Measured on an Ubuntu 24.04 Linux host with Python 3.12, MuJoCo 4.2.0 and
OSMesa (`MUJOCO_GL=osmesa`):

- **Startup to `hello`**: median `0.72–0.75 s`.
- **`efferent conformance`**: all 7 active checks pass in both scenes
  (`unknown_goal_fails_closed`, `unsupported_command_fails_closed`,
  `cancel_confirms_hold`, `cancel_hold_drift`,
  `busy_or_braking_refuses_conflicts`, `deadman_latch`, `deadman_stop`);
  `cancel_by_id_does_not_affect_other_goals` is skipped because the driver runs
  one goal at a time and declares no independent concurrent probe command.
- **Free probe cancel (5 fresh processes, cancelled at 0.55 s, peak
  `0.403 rad/s`)**: median cancel confirmation **`584.5 ms`** (max `587.0 ms`),
  maximum 1 s TCP drift over both arms **`0.0045 mm`**.
- **50 g payload lift cancel (5 fresh processes, cancelled at 0.55 s, peak
  `0.504 rad/s`)**: median cancel confirmation **`596.6 ms`** (max `598.6 ms`),
  maximum 1 s TCP drift **`0.0469 mm`**; the block stayed held in 5/5 runs.
- **Task loops** (live unit tests): `default` sorts both blocks into their
  bins; `bimanual_handover` delivers `parcel` to `right_target` with the pick,
  handover and release recorded in the physics log and no keep-out violation.

## Limits

- Simulation only; no hardware path, no Interbotix/ROS, Dynamixel or LeRobot
  bridge.
- Straight-line Cartesian (`move_ee`) and joint-space (`move_j`) paths with
  collision rejection, not sampling-based collision-avoidance planning.
- The handover goes through the table: there is no in-air regrasp between the
  two grippers.
- The Universal workspace covers x from −0.32 to −0.04 m on the left and
  0.04 to 0.32 m on the right. The centre line at x = 0 lies outside both
  ranges. The handover waypoint and the long bar centre fall in this gap.
  This is a workspace restriction. The separate tabletop handover scene
  uses its own planner bounds.
- The ViperX 300 6DOF has no redundancy: top-down grasps are reachable roughly
  from 0.1 m to 0.47 m in front of each base, and some orientations have no
  solution.
- Physics is paced against wall time and can lag under heavy CPU load. Only
  Linux CPU rendering with OSMesa was tested.
