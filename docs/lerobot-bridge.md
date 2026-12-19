# LeRobot bridge (mock-only)

[`lerobot_bridge.py`](../tools/bridges/lerobot_bridge.py) is an external
[stdio JSONL v1](driver-protocol.md) driver that drives a robot through a small
adapter shaped like the Hugging Face LeRobot `Robot` interface. It ships four
topology presets, needs no changes to the Rust runtime and uses only the Python
standard library.

> **Status: mock-only; does not open serial/USB/CAN ports and has never run on
> physical LeRobot hardware.** The only adapter is a deterministic in-process
> mock. Nothing imports `lerobot`, a motor SDK or a bus library, and the bridge
> refuses to start without `--mock --simulated`. The Python tests,
> `conformance::run_driver_suite` and `efferent conformance` have passed
> against the mock only. None of this certifies stopping times or safety on
> hardware.

## Check the protocol locally

From the repository root on a POSIX host with Python 3.10+ and Rust, run

```sh
python3 -m unittest tools.bridges.test_lerobot_bridge
cargo test --test lerobot_conformance
cargo run --bin efferent -- conformance --driver-cmd 'python3 tools/bridges/lerobot_bridge.py --mock --simulated --preset so101'
```

Every preset gives the same CLI result. `cancel_by_id_does_not_affect_other_goals`
is skipped because the bridge runs one goal at a time across all arms and
grippers.

```text
PASS hello
PASS unknown_goal_fails_closed
PASS unsupported_command_fails_closed
PASS cancel_confirms_hold
PASS cancel_hold_drift
PASS busy_or_braking_refuses_conflicts
SKIP cancel_by_id_does_not_affect_other_goals  driver declared no independent concurrent probe command
PASS deadman_latch
PASS deadman_stop
```

`hello.capabilities.simulated` is always `true`, the explicit declaration that
`efferent-eval --robot ext` requires.

## Presets

Select one with `--preset` (default `so101`). Motor names are the LeRobot
observation and action keys without the `.pos` suffix. `move_j` takes the arm
joints of all arms in the order listed.

| Preset | Arms (`state.tcp` keys) | `move_j` length | Joints | Grippers | Geometry and limits |
| --- | --- | --- | --- | --- | --- |
| `so101` | `arm` | 5 | `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll` | `gripper` | SO-101 URDF (see [References](#references-and-licenses)) |
| `mock_5dof` | `arm` | 5 | same names as `so101` | `gripper` | nominal placeholder |
| `mock_bimanual` | `left`, `right` | 12 | `{left,right}_` + `waist`, `shoulder`, `elbow`, `forearm_roll`, `wrist_angle`, `wrist_rotate` | `left_gripper`, `right_gripper` | nominal placeholder |
| `mock_7dof` | `arm` | 7 | `joint_1` … `joint_7` | `gripper` | nominal placeholder |

Only `so101` uses numbers from a published robot model. The other three
presets use round, made-up link lengths and joint limits so the mock has a
plausible shape. **They do not model any real robot**, and their joint zero
and direction conventions are not taken from any vendor. Motor key names follow
the LeRobot Koch, ALOHA and OpenArm configurations respectively; the geometry
is a placeholder. Replace it with the robot's own calibrated model before any
hardware work. `mock_bimanual` omits ALOHA's mechanically coupled shadow
motors.

## Commands and state

```json
{"id":1,"op":"start","command":"move_j","args":{"q":[0.3,-0.2,0.25,0.1,-0.4]}}
{"id":2,"op":"start","command":"grip","args":{"action":"close"}}
{"id":3,"op":"start","command":"grip","args":{"action":"open","gripper":"left_gripper"}}
{"id":4,"op":"observe","what":"state","args":{}}
```

- `move_j` takes exactly `q`, finite absolute angles in radians for every arm
  joint. It is resumable. Targets outside the soft limits are refused. The
  bridge streams one position setpoint per control tick (5 ms) along a
  synchronized symmetric trapezoid with a quarter of the duration T per ramp.
  For the largest travel D the peak speed is 4D/3T and the peak acceleration
  16D/3T². T respects `--joint-speed` (default 0.5 rad/s) and `--joint-accel`
  (default 1.5 rad/s²) and is at least one second plus the deadman interval,
  so a repeated probe stays interruptible. Success needs every joint within
  0.005 rad of its target and below 0.005 rad/s after the profile ends.
- `grip` takes `action` (`open` or `close`) and an optional `gripper` name.
  Without a name it moves every gripper. It uses the same profile toward the
  gripper's upper (open) or lower (closed) limit and is not resumable. The
  result maps each moved gripper to its measured `pos` and `holding`. A close
  that stops short of its target succeeds with `holding: true`.
- `state` contains `joints.names`, `joints.pos` (rad), `joints.vel` (rad/s),
  `grippers.<name>.pos` and `tcp.<arm>.pos`, the nominal tool position (m) of
  each arm from forward kinematics. `probe.hold_pos` points at the first arm's
  `tcp.<arm>.pos`, so the conformance drift check covers that arm only. The
  Python tests also check the second `mock_bimanual` arm.
- LeRobot robots report positions only. `joints.vel` is a position difference
  over at least 10 ms.
- Only one goal runs at a time. Starts are refused while a goal is active or
  any joint is moving.

## Stop and failure behavior

- `cancel`, the deadman, stdin EOF and every fault use one hold path: read a
  fresh observation, freeze every motor's goal at the measured position and
  stop streaming. `cancel` replies `canceled` only after fresh samples show
  every joint below 0.005 rad/s and within 0.005 rad of the frozen position
  for 30 ms. Otherwise, after 400 ms, it latches a fatal fault.
- `--deadman-ms` defaults to 500 (range 100–10000). Any request with a valid
  `id` feeds it, including refused ones. When it expires, the active goal
  reports `aborted` with `deadman timeout`, and `alive`, `start`, `observe`
  and `recover` return `fault: "fatal"` until restart. `goal` stays readable.
- An overload reported by the adapter, or an `OSError` (which includes
  `ConnectionError`) from `get_observation` or `send_action`, is
  `fault: "recoverable"`. The bridge aborts the goal and holds. If the hold is
  not confirmed within 400 ms the fault becomes fatal. `recover` refuses fatal
  faults and unconfirmed stops, calls the adapter's `clear_fault`, and replies
  `ok` only when no motor reports overload and the joints hold for 30 ms.
- A malformed observation (missing key or non-finite position), a measured
  angle more than 0.005 rad outside the soft limits, and motion that does not
  finish within T plus two seconds latch a fatal fault.

## Adapter protocol

The bridge talks to one object with five methods. Positions are radians in
the preset's joint convention, keyed `"<motor>.pos"` as in LeRobot.

| Method | Contract |
| --- | --- |
| `connect()` | Open the robot. Called once when the bridge starts. |
| `get_observation()` | Return `{"<motor>.pos": float}` for every preset motor, plus `"<motor>.overload": 1.0` for a motor whose protection tripped. Raise `OSError` on a bus error. |
| `send_action(action)` | Write absolute position goals `{"<motor>.pos": float}` for a subset of motors. Raise `OSError` on a bus error. |
| `clear_fault()` | Re-enable torque with each goal at the present position, only where the cause has cleared. |
| `disconnect()` | Close the robot. Called after the final hold on exit. |

The mock (`MockRobot`) implements this protocol. Each motor is a position
servo with a proportional loop behind a 3 rad/s speed and 10 rad/s²
acceleration limit, stepped in 5 ms increments on the bridge's clock. Tests
inject an external load (`MockRobot.external`; a value of 1 trips overload,
turns torque off and lets the joint coast to rest), an object between the jaws
(`MockRobot.jaw_stop`) and a silent bus (`MockRobot.link_down`). There is no
gravity, backlash, sensor noise or quantization.

## Connecting a real LeRobot robot (not implemented)

This change contains no hardware path, and the bridge refuses to start
without `--mock --simulated`. A hardware adapter belongs in a separate change
that is tested on a physical robot. It would wrap a LeRobot robot object, from
`lerobot.common.robot_devices` in older releases (`ManipulatorRobot`, whose
`capture_observation()` and `send_action()` use tensors in motor order) or
from `lerobot.robots` in newer ones (`Robot.get_observation()` and
`send_action()` with `"<motor>.pos"` dictionaries), and it would have to:

- import `lerobot` lazily inside the hardware backend, never at module level,
  so the mock path keeps working without it;
- convert LeRobot's calibrated units (degrees or a normalized range, depending
  on the release, robot and configuration) to radians in the preset's zero and
  direction convention, and convert goals back;
- read servo status (overload, voltage, temperature) through the robot's motor
  bus and report it as `"<motor>.overload"`, because LeRobot observations do
  not include it;
- translate LeRobot's connection errors into `OSError`;
- check what `disconnect()` does to torque. Some LeRobot followers can disable
  torque on disconnect, which drops a loaded arm;
- decide whether to keep LeRobot's `max_relative_target` clipping. It changes
  the streamed path and can make a move time out.

### Hardware acceptance gates

Before any hardware backend is merged, all of these must hold on the physical
robot, with an emergency stop in reach and reduced speed:

1. The preset's geometry, limits, zero and direction match the calibrated
   robot, verified joint by joint at low speed. Placeholder presets are
   replaced first.
2. `hello` declares `simulated: false`, and the hardware path is gated behind
   its own explicit flag in addition to `efferent run --robot ext
   --hardware-ack`.
3. Freezing the goal stops each joint. Measure braking distance and time at
   peak speed under load. The servo's own acceleration setting does the
   braking, and gravity can make a loaded joint sag.
4. The 0.005 rad and 0.005 rad/s hold thresholds are confirmed or retuned
   against real encoder quantization and noise. The `cancel_hold_drift` check
   stays under its 2 mm limit.
5. Deadman, stdin EOF, `SIGKILL` of the bridge, a pulled USB or CAN cable,
   an overload trip and `recover` all end in a held, stationary arm. After
   `SIGKILL` the servos keep their last streamed goal, so verify that it holds.
6. The streaming rate fits the bus. A 5 ms tick with a read and a write per
   tick may exceed some buses, especially with two arms.
7. For bimanual robots, collisions between the arms are handled elsewhere. The
   bridge checks only per-joint limits.
8. `efferent conformance` passes against the robot, then the
   `efferent run --robot ext --hardware-ack` pre-flight gate.

## References and licenses

- SO-101 joint limits and joint origins for `tcp.arm.pos` are taken from
  `Simulation/SO101/so101_new_calib.urdf` in
  [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
  (Apache-2.0), as in [the SO-101 driver](so101.md). Only these numbers are
  used. No mesh or other file is copied.
- The adapter methods and `"<motor>.pos"` keys follow
  [huggingface/lerobot](https://github.com/huggingface/lerobot) (Apache-2.0).
  No LeRobot code is included or imported.
- `mock_5dof`, `mock_bimanual` and `mock_7dof` reuse only the motor key names
  of the LeRobot Koch, ALOHA and OpenArm configurations. Their geometry and
  limits are placeholders, not taken from any vendor model.
