# ROS 2 bridge

[`ros2_driver.py`](../tools/drivers/ros2_driver.py) is an external
[stdio JSONL v1](driver-protocol.md) driver for a revolute arm and an optional
planar base. It needs no changes to the Rust runtime.

**Verification so far covers the local mock backend only.** Python tests,
`conformance::run_driver_suite` and `efferent conformance` passed without ROS
installed. The ROS transport has not been run against a ROS 2 installation,
Gazebo, MoveIt or physical hardware. The live simulation milestone remains open.

## Check the protocol locally

From the repository root on a POSIX host with Python 3.10+ and Rust, run

```sh
python3 -m unittest tools.drivers.test_ros2_driver
cargo test --test ros2_conformance
cargo run --bin efferent -- conformance --driver-cmd 'python3 tools/drivers/ros2_driver.py --mock --drive' --json
```

The mock replaces the ROS transport with cubic joint interpolation, velocity
decay and odometry with finite braking. The same bridge handles requests,
deadlines and stop confirmation. The CLI checks hold, drift, conflicts and both
deadman checks. It skips independent concurrent goals because the bridge
serializes the arm and base. The Python tests also cancel an old ID while
another goal runs.

## Interface and configuration

| Protocol operation | ROS 2 interface | Flags and defaults |
| --- | --- | --- |
| `move_j` | [control_msgs/action/FollowJointTrajectory](https://github.com/ros-controls/control_msgs/blob/master/control_msgs/action/FollowJointTrajectory.action) | `--action /joint_trajectory_controller/follow_joint_trajectory` |
| `observe("state")` | [sensor_msgs/msg/JointState](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/JointState.msg) | `--joint-states /joint_states --joints joint1,joint2,joint3` |
| Optional tool pose | TF lookup of TOOL in BASE | `--tf BASE TOOL`, off by default |
| Optional `drive` | geometry_msgs/msg/Twist and [nav_msgs/msg/Odometry](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg) | `--drive --cmd-vel /cmd_vel --odom /odom`, disabled by default |

Use `--joints` to list all controller joints in command order. The bridge
reorders feedback by name. Every configured joint needs a finite position and
measured velocity in the same stamped message. Set `--limits` to a JSON array
of inclusive lower and upper bounds in radians in that order. The default is
[-π, π] for each joint. Supply the actual model limits before connecting.

```json
{"id":1,"op":"start","command":"move_j","args":{"q":[0.1,-0.2,0.05]}}
{"id":2,"op":"observe","what":"state","args":{}}
```

The absolute target `q` is resumable. The trajectory has two points, measured
start and target, both with zero velocity. With the controller's
[cubic spline interpolation](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html),
peak speed and acceleration for the largest joint travel D are 1.5D/T and
6D/T². The bridge chooses T to satisfy `--joint-speed` (0.2 rad/s) and
`--joint-accel` (0.5 rad/s²), with a minimum of one second plus the deadman
interval so repeated probes remain interruptible. Controller settings and
tracking errors still matter. Success requires a successful action result,
stationary feedback and joint errors at most 0.005 rad.

State contains `joints.names`, `joints.pos` (rad) and `joints.vel` (rad/s).
With TF, it also contains `tcp.pos` (m) and `tcp.quat_xyzw`. Use TF for a
Cartesian drift check at `/tcp/pos`. The core expects exactly three numbers.
Without TF, a three-joint setup uses `/joints/pos` as an angular drift proxy.
The numeric threshold is then 0.002 rad in joint space, even though the CLI
labels drift in mm. Other joint counts retain every joint in state and skip
the drift check without TF.

```json
{"id":3,"op":"start","command":"drive","args":{"forward_m":0.15,"turn_rad":-0.3}}
```

Drive turns first (up to ±π/2 rad), then translates (up to ±0.5 m). Both fields
are required and at least one must be nonzero. The relative command cannot be
resumed. It uses signed yaw change and displacement projected along the heading
at the start of translation. Commands are capped at 0.3 rad/s and 0.1 m/s.
Each segment lasts at most 0.5 s before the bridge sends zeros and waits for
stationary odometry. Final tolerances are 0.015 rad and 0.005 m. The bridge
reports `base.xy_yaw` in state and returns `xy_yaw` (m, m, rad) as the drive
result. Overshoot beyond tolerance or a motion timeout latches a fatal fault.

## Connecting a Gazebo or MoveIt simulation

**Conformance moves the robot without interactive approval and deliberately
stops heartbeats.** Use an isolated simulation graph with no hardware or
other motion writers. Check clearance for up to 0.1 rad on the first joint
and, with `--drive`, up to 0.08 m forward. The probe uses the initial joint
state and available range. It has no collision model.

Source the ROS 2 and simulator workspaces in the shell that starts Efferent.
The Python interpreter needs `rclpy`, `action_msgs`, `control_msgs`,
`trajectory_msgs` and `sensor_msgs`. Add `tf2_ros` for tool feedback and
`geometry_msgs` and `nav_msgs` for drive. Start the simulator, unpause it,
and check the endpoints with `ros2 action list -t` and `ros2 topic list -t`.
Allow up to 10 seconds for discovery and initial feedback.

For a Gazebo model with ros2_control, use a joint state broadcaster and a
joint trajectory controller with spline interpolation. Adapt these example
names, frames and limits to the model. Add `--drive` only if the subscriber
accepts **unstamped** Twist and publishes measured odometry.

```sh
efferent conformance --driver-cmd 'python3 tools/drivers/ros2_driver.py --simulated --action /arm_controller/follow_joint_trajectory --joints shoulder,elbow,wrist --limits "[[-1.5,1.5],[-2,2],[-1,1]]" --tf base_link tool0 --drive' --json
```

For a MoveIt setup, use the controller name and action namespace configured
for trajectory execution. For example, with an arm-only controller named
`manipulator_controller`, run

```sh
efferent conformance --driver-cmd 'python3 tools/drivers/ros2_driver.py --simulated --action /manipulator_controller/follow_joint_trajectory --joints j1,j2,j3,j4,j5,j6 --limits "[[-2,2],[-1,1],[-2,2],[-2,2],[-1,1],[-2,2]]" --tf base_link tool0'
```

The bridge sends trajectories directly to that controller. It bypasses
MoveIt's planning and collision checks. Keep MoveIt execution idle. The
existing G1-D and UR packs both require additional commands including
`move_ee`. Interactive use requires a compatible pack.

## Stop and failure behavior

- `cancel` targets only the given goal. The bridge waits for a CANCELED or
  ABORTED action result and a subsequent JointState with every speed below
  0.005 rad/s. Acceptance of the cancel request alone is insufficient.
- Base cancellation repeatedly publishes zero Twist until new odometry shows
  linear speed below 0.002 m/s and angular speed below 0.005 rad/s. Both
  commands are refused during motion and for 200 ms after the base stops.
- Missing or stale feedback (250 ms), unavailable endpoints or an unconfirmed
  stop (800 ms) lock out motion. Use synchronized timestamps and a feedback
  rate comfortably above 4 Hz. `--deadman-ms` defaults to 1000 (range
  100–10000). A shorter deadman can expire while awaiting stop confirmation.
- The watchdog uses monotonic wall time. Silence or stdin EOF triggers arm
  cancellation and, when enabled, zero Twist. The active goal reports
  `aborted`. A live process keeps goal status readable and returns
  `fault: "fatal"` for further motion, liveness or recovery requests until
  restarted. EOF allows up to 800 ms for stop feedback before exit.
- Only `--simulated` opts into the simulation declaration used by evaluation.
  With ROS it enables `use_sim_time` and requires advancing simulation time.
  With `--mock` it refers to the local model. A clock cannot prove that the
  graph is isolated from physical devices.
- A lost transport, blocked middleware, late goal acceptance or killed bridge
  can prevent delivery of a stop. Use an independent controller timeout for
  Twist, controller-side motion safeguards and an independent emergency stop.
  The mock checks provide no physical stopping-time or safety certification.
