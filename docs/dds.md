# DDS backend

`--robot dds` moves the arms over Unitree's low-level DDS interface (`rt/lowcmd`, `rt/lowstate`), the messages the real robot takes, instead of the launcher's `move_ee`. Camera images can come from Unitree's image server, teleimager, over ZMQ as on the real robot (`--camera teleimager:<host>`, [below](#camera)); otherwise they come from the launcher. Object positions come from the launcher (the simulator's ground truth) by default, or from the cameras with `--objects vision` ([docs/vision.md](vision.md)). With teleimager frames and `--camera-calib`, the camera geometry is computed from the calibration file and this driver's own joint state, and nothing about the cameras comes from the launcher ([below](#vision)). The skills (pick, reach, home, grip) are the same code for both backends.

By default it only drives the simulator (`unitree_sim_isaaclab`, G1-D with Dex1 grippers): it refuses any DDS domain other than 1 and any interface other than `lo`. Only hardware mode (`--hardware-ack`, [below](#hardware-mode)) lifts that lock, under conservative limits and a pre-flight gate. Hardware mode has never run on a real robot.

## Build and run

Needs CycloneDDS 0.10 (C) built with its `idlc`, and the G1-D URDF.

```sh
export CYCLONEDDS_HOME=/path/to/cyclonedds/install   # has bin/idlc, include/, lib/libddsc.so
cargo build --release --features dds
./target/release/efferent run --robot dds --urdf /path/to/g1_d_with_dex1_1.urdf \
    --script examples/demo.json --no-approval
```

The runtime must run on the simulator's machine (DDS on `lo`); the launcher is reached at `--launcher` as before. Options: `--dds-domain` (1), `--dds-iface` (`lo`), `--urdf`, `--camera` (`launcher` or `teleimager:<host>`), `--camera-calib`, `--wrist-calib` and `--wrist-calib-urdf` (camera geometry, [docs/vision.md](vision.md#camera-geometry)). A trace of the driver (goals with start and end joints, freezes, stillness) goes to `runs/<UTC time>-dds.jsonl` next to the session log.

The feature `dds` is off by default. It is built and tested weekly and on demand in CI (CycloneDDS 0.10.5 from source). Everything that does not touch DDS (message layout and CRC, kinematics, the driver against a simulated bus) is outside the feature and runs in the normal `cargo test`.

`examples/dds_pick.rs` runs one skill without a model, for checking the driver: `cargo run --release --features dds --example dds_pick -- --urdf <urdf> tangerine`. With `--detector-cmd` it picks in vision mode (options in the file).

## What happens at start

1. Domain and interface are checked: domain 1 on `lo` only, unless hardware mode is on; then its limits are checked instead and refuse the start if they exceed the ceiling. With `--camera teleimager:<host>`, the camera configuration is read from `<host>:60000`; no answer within 2 s and the runtime does not start.
2. The URDF is read; joints, limits, masses and the TCP (Dex1 base + 0.113 m along x) come from it.
3. The launcher is asked to `release_arms`: it stops publishing its own hold. The DDS backend's launcher client may only call `scene_get_objects`, the camera, `release_arms` and `sim_status`; it can never call `move_ee` or `set_gripper`. The launcher backend's own list does not include `release_arms`.
4. The driver listens on `rt/lowcmd` for one second. If any other program is publishing there, it refuses to start ("not taking over").
5. The fast loop starts: one command per robot state (about 88 states/s in the simulator), holding the measured pose.
6. In hardware mode, the pre-flight gate runs before the first model turn ([below](#hardware-mode)).

If another `rt/lowcmd` writer appears while running, the driver stops commanding and every goal reports the conflict, as the launcher does with `CONTROL_CONFLICT`.

## Camera

`look` reads a frame the same way on the simulator and on the robot: teleimager publishes each camera on a ZeroMQ PUB socket, one message per frame, the bytes of one JPEG, no topic. Its REP socket on port 60000 answers any request with the camera configuration (JSON); the runtime takes each camera's port from it, so it does not assume the simulator's ports:

| Camera (`look`) | Topic in the configuration | Simulator port | Image |
|---|---|---|---|
| `head` | `head_stereo_camera` | 55555 | left and right eye side by side, 1280×480 |
| `left_wrist` | `wrist_left_camera` | 55556 | 640×480 |
| `right_wrist` | `wrist_right_camera` | 55557 | 640×480 |

A camera matches by topic name (`head…`; `wrist` with `left` or `right`), and must have ZMQ enabled (`enable_color_zmq`, or `enable_zmq` in TeleImager 2.0). Each `look` connects, subscribes, takes the first frame and closes; no frame within 2 s is an error for the model, like a launcher error. The launcher's `/api/camera` hands on the same teleimager frame unchanged, so the model sees the same image either way.

The client is a minimal ZMTP 3.0 implementation (`src/teleimager.rs`, NULL security, SUB and REQ only) on tokio, which the runtime already uses; no ZeroMQ library is linked. Its tests replay bytes recorded from the simulator's teleimager (pyzmq on libzmq 4.3.5). It has only been run against the simulator; a real robot's teleimager uses the same protocol, but this has not been tried. CURVE-encrypted image servers are refused.

## How it moves

- **Every command enables every upper-body motor** (arms, waist yaw, grippers); a motor left out of a command goes limp. Gains are Unitree's (arms kp 80/80/80/80/40/40/40, kd 3/…/1.5). Feed-forward torque holds the arms against gravity (from the URDF's masses), clamped per joint.
- **A motion is a straight TCP line**, cut into steps of at most 5 mm / 2°; each step is solved by IK starting from the previous one, so the arm stays on one configuration. IK keeps every joint 0.05 rad inside its limits. If a step needs a joint to move more than 0.2 rad, that step is solved again in eight parts; if the parts are not much smaller (a jump to another arm configuration) the goal is refused and nothing moves. A goal that cannot be reached along the line is refused the same way.
- **Timing is robot time** (the state's tick), so a simulator slower than real time does not speed motions up. Peak speeds: 0.1 m/s along the line, 0.6 rad/s of TCP rotation, 0.6 rad/s per joint, on a minimum-jerk profile.
- **Settling**: after the trajectory ends, the goal succeeds once the TCP is within 5 mm / 2° for 0.3 s. A small integral term corrects steady offsets (friction in the simulator), at most 0.15 rad per joint. Not within tolerance 5 s after the end: aborted, holding.
- **Gripper**: Dex1 position ramp over 1 s, done when the motor is still for 0.3 s; holding means the measured opening stays more than 3 mm wider than commanded. Cancelling a gripper goal freezes it at its current opening.

## Hold and stop

Hold means the fast loop keeps sending the current setpoint; it never means it stops sending.

| Event | What the arm does |
|---|---|
| Goal cancelled (interrupt) | Arm or gripper freezes at the setpoint of that instant, velocity target zero, no feed-forward of the motion. `cancel_goal` returns once that frame has been sent. |
| Follow error (a joint more than 0.5 rad from its setpoint) | Goal aborted; holds the measured pose. |
| Robot state lost for 3 s | Every goal aborted; setpoints frozen; commands keep going out. |
| Another `rt/lowcmd` writer | Driver stops commanding; goals report the conflict. |
| Process ends | Commands stop; the simulator keeps applying the last one. |

**There is no collision avoidance.** The TCP moves on a straight line, but nothing checks what the arm or the gripper sweeps through. The skills' workspace box still applies to every target.

## Hardware mode

`--hardware-ack` is the only switch that lifts the simulator lock. Nothing here has run on a real robot: it is what the code enforces, tested in `cargo test` against the simulated bus and the built-in simulator.

- **Approval stays on.** `--hardware-ack` with `--no-approval` is refused before anything starts. `efferent-eval` runs without approval, so it refuses `--hardware-ack`; `examples/dds_pick.rs` has no approval and stays on the simulator.
- **Limits.** Without `--hardware-limits <file>` the conservative limits apply. A file may lower them, never raise them: a value above the ceiling or not positive, a workspace range that is empty or outside the ceiling's, an unknown or missing field, and the runtime does not start (nothing is clamped). `--hardware-limits` is refused with any backend other than `--robot dds`.

| Limit (file field) | Default in hardware mode | Ceiling | Simulator |
|---|---|---|---|
| Joint speed (`max_speed`) | 0.3 rad/s | 0.5 rad/s | 0.6 rad/s |
| Joint acceleration (`max_accel`) | 0.5 rad/s² | 1.0 rad/s² | unbounded |
| TCP speed along a line (`lin_speed`) | 0.05 m/s | 0.1 m/s | 0.1 m/s |
| TCP acceleration along a line (`lin_accel`) | 0.1 m/s² | 0.25 m/s² | unbounded |
| TCP rotation rate (`ang_speed`) | 0.3 rad/s | 0.5 rad/s | 0.6 rad/s |
| Workspace, base frame (`workspace`) | x 0.20–0.70, y −0.45–0.45, z 0.62–1.10 m | the same box | none |

```json
{"max_speed": 0.3, "max_accel": 0.5, "lin_speed": 0.05, "lin_accel": 0.1, "ang_speed": 0.3,
 "workspace": [[0.20, 0.70], [-0.45, 0.45], [0.62, 1.10]]}
```

- **How they act.** The speeds work as in [How it moves](#how-it-moves). The accelerations lengthen a motion until the minimum-jerk profile's peak acceleration (10/√3 × the stretch covered at a speed limit / T²) stays within them on every path stretch; at the 5 mm path points the rate can still change in steps, as without hardware mode. The workspace box is the G1-D skills' box; every `move_ee` target is checked against it before IK, and a target outside is refused with nothing moved. Only the target is checked: not the line from a start outside the box, not what the elbow sweeps. The base (`drive`) keeps its limits from `src/base.rs`, the gripper its 1 s ramp. All of this lives in `src/dds/driver.rs` (`HardwareGuardrails`, `configure`), outside the `dds` feature.
- **Pre-flight gate.** Before the first model turn the runtime asks on the terminal to run the driver's probe, then runs the pre-flight checks ([docs/architecture.md](architecture.md#pre-flight-gate)): `alive`, a declared probe with `hold_pos`, unknown goals and undeclared commands refused, the probe cancelled after 0.4 s with the cancel confirmed and the TCP within 2 mm over the next second, `alive` again. On this backend the probe (`move_ee` of the left arm to [0.40, 0.15, 0.78]) runs under the hardware limits above. Any failure, or a refused prompt, and no model turn happens.

## Base

`drive` turns the base in place, then drives straight (at most 0.5 m and 90° per call, 0.1 m/s, 0.3 rad/s; limits and control law in `src/base.rs`, shared with the launcher backend).

- **Twist goes out only while a drive runs**, on `rt/cmd_vel_no_limit`, once per fast-loop cycle, closed loop on `rt/slamware_ros_sdk_server_node/odom`. The speed is proportional to the distance left after the predicted coast (0.14 s delay and 1.2 m/s² braking measured on the real base), so the base slows down near the goal instead of relying on the brake. Arrived within 1.5 cm / 0.02 rad and still.
- **Every end of a drive brakes**: arrived, cancelled, preempted by a new drive or aborted, the loop sends zero velocity for 0.5 s of robot time, then nothing. A new drive that preempts a running one starts after that brake; while the base brakes, a new drive is refused.
- **Blocked**: when over 1.5 s of robot time the base moved less than 40% of what was commanded, the goal is aborted (`blocked: …`) and the base brakes. Unit-tested only; not provoked in the simulator.
- **Another `rt/cmd_vel_no_limit` writer** ends the drive without a brake (no fighting another sender) and refuses new drives for 2 s.
- **Arms and base**: a drive is refused while an arm or gripper goal runs, and arm and gripper goals while the base drives or brakes. The arms are held throughout.
- No odometry, or robot state lost: the drive is aborted and brakes. If the process dies, the simulator stops the base by itself after 0.3 s without a command.

On 2026-12-17 (instance at about 0.3× real time, arms held by this driver): backing 15 cm ended 12.5 mm short, a return of 0.225 m 12.3 mm short, turns of ±0.3 rad 9 mrad short, all within tolerance; cancelled at 0.1 m/s, the base slid 34 mm. Arm TCPs moved at most 0.7 mm during the drives. One run.

## Measured

On 2026-12-17, in `unitree_sim_isaaclab` (supermarket task, robot at the produce counter, about 0.32× real time), with the runtime on the simulator's machine, DeepSeek V4.1 Flash, and the demo script ([examples/demo.json](../examples/demo.json): "bring me an apple", then 1.5 s into the reach "no, the tangerine, not the apple"). One run of each backend under the same conditions, plus two further DDS runs noted below. Times are wall clock unless marked robot time.

| | Launcher backend | DDS backend |
|---|---|---|
| Interrupt → hold confirmed | 3 ms (the launcher's acknowledgement; since 2026-12-18 the cancel waits up to 2.5 s for the arms to be at rest, [below](#conformance)) | 2 ms (the frozen frame has been sent) |
| Interrupt → arm joints below 0.05 rad/s | 344 ms (from a passive `rt/lowstate` reader) | under 1 ms: the arm had barely started (below) |
| Result | Right arm holding the tangerine (68.7 mm), tangerine lifted 0.118 m, apples not touched | Right arm holding the tangerine (68.9 mm), tangerine lifted 0.118 m, apples not touched |
| TCP error, grasp / after lifting | 1.93 / 0.79 mm | 2.29 / 2.71 mm |
| New pick started → tangerine lifted | 30.2 s | 58.0 s |

The DDS backend's motions are slower (the speed limits above), so 1.5 s after the reach began its arm had hardly moved; the interrupt-to-still time of the demo says nothing there. Cancelled in the middle of a reach instead (`dds_pick --cancel-after 14`, the arm near its peak speed), the arm was below 0.05 rad/s 358 ms after the frozen frame was sent (110 ms robot time). The launcher's 344 ms above is roughly the same in robot time (about 110 ms).

Before these runs one more DDS run failed: the left arm's lines toward the apple were refused (a wrist joint reaching its limit margin looked like a singularity), and a reach the model asked for afterwards ran into something on the counter and was aborted 72 mm short, holding. The refusal is fixed (the step is solved again in parts); the second is what no collision avoidance means. Earlier, before motions were straight lines, the arm swept a tangerine aside on the way to it.

A later run (the first attempt of the DDS recording, [media/runs/20261217-083631.jsonl](../media/runs/20261217-083631.jsonl)) had the tangerine's first line refused "74% of the way: 1 mm / 0 deg off". Not out of reach: three quarters of the way the right wrist pitch sits on its limit margin, and IK kept stepping that pinned joint, so it stopped 0.2–0.85 mm short of the waypoint (depending on the waist posture), against a 1 mm acceptance. Whether a run fails depends on where the launcher left the arm at home. IK now leaves a joint pinned on its bound out of the step and solves with the others; on that line every waypoint lands within 0.1 mm (test `ik_converges_with_a_joint_on_its_margin`, with the joint values of that run). After the fix, the demo started from the launcher's home (the same procedure) and picked the tangerine; its line ended with the wrist pitch on the margin. One run.

The demo ran twice on the DDS backend after the fix, both picked the tangerine; the table shows the second.

On 2026-12-17, the same setup (simulator instance on its own GPU, about 0.3× real time) ran once with `--camera teleimager:127.0.0.1`, the demo preceded by "look at the counter with the head camera and tell me which fruit you see". The model called `look` (head); the frame came back 0.1 s later and the model described the baskets. Packet capture on the simulator's loopback during the run: one connection to 60000 at start, one to 55555 at the `look`, no `/api/camera` request to the launcher. The rest of the demo went as above: the reach to the apple held 6 ms after the interrupt, the right arm lifted the tangerine 0.119 m, the apples were not moved.

## Conformance

`tests/isaac_conformance.rs` runs the driver conformance suite (`src/conformance.rs`) against both backends in Isaac Sim 6.2 (`unitree_sim_isaaclab`, supermarket task). Both tests are ignored by default and move the simulated robot:

```sh
export EFFERENT_ISAAC_URL=http://127.0.0.1:8090
cargo test --test isaac_conformance -- --ignored --nocapture isaac_launcher
EFFERENT_G1D_URDF=/path/to/g1_d_with_dex1_1.urdf \
  cargo test --features dds --test isaac_conformance -- --ignored --nocapture dds_robot
```

The DDS test takes `EFFERENT_DDS_DOMAIN` (1) and `EFFERENT_DDS_IFACE` (`lo`) like `--dds-domain` / `--dds-iface`, writes its driver trace to the temporary directory, and at the end drops the driver and waits 2.5 s, so the launcher can take the arms back. The suite's clock runs in robot time: each wait is divided by the real-time factor measured on the launcher's clock just before the suite (0.26–0.29 in these runs), so the 1 s drift check spans 1 s of robot time.

On 2026-12-18, in simulation only (Isaac Sim 6.2 at about 0.26–0.29× real time, the tests on the simulator's machine, arms at the launcher's home at start). Not a real robot.

| Check | Launcher backend | DDS backend |
|---|---|---|
| `unknown_goal_fails_closed` | PASS | PASS |
| `unsupported_command_fails_closed` | PASS | PASS |
| `cancel_confirms_hold` | PASS: confirmed 477 / 576 ms after the cancel | PASS: 6 ms (the frozen frame has been sent) |
| `cancel_hold_drift` (1 s robot time, < 2 mm) | PASS: 0.24 / 0.09 mm | PASS: 0.04 mm |
| `busy_or_braking_refuses_conflicts` | PASS (declares no braking, below) | PASS: arm and drive refused while braking, the arm accepted 0.6 s of robot time later |
| `cancel_by_id_does_not_affect_other_goals` | SKIP: the launcher runs one `move_ee` goal for both arms | PASS: the right arm kept executing while the left was cancelled |
| Suite | 6.7 / 6.9 s, two runs | 9.9 s, one run |

Re-run of the launcher backend with the 2.5 s limit described below (0.28× real time): 5 passed and 1 skipped as before. `cancel_confirms_hold` confirmed 356 ms after the cancel, `cancel_hold_drift` measured 0.09 mm, and the suite took 7.2 s.

What the first runs found, and what changed:

- **Launcher: cancel returned before the arm held.** The launcher's `cancel_goal` only marks the goal; its next control step commands the measured joints, and an arm that was moving settles under that hold. Cancelled during the probe, the left TCP moved 3.39 mm after the cancel returned (2.8 mm within 30 ms of robot time, still within about 100 ms). The launcher backend now confirms a cancel once both TCPs moved less than 0.2 mm over 50 ms of robot time (at most 1 s of robot time and 2.5 s of wall time, otherwise the cancel is not confirmed and the error names the arm still moving). That makes its hold confirmation 140–580 ms of wall time here instead of 3 ms; the eval results recorded before 2026-12-18 measured the acknowledgement. The wall time limit was 5 s at first. That is longer than the runtime's 3 s for a stop, which then reported the stop unconfirmed without a reason. An arm stopped while it lifts an object sinks under the object's weight for about 0.9 s of robot time after the cancel, and at 0.28× real time that takes longer than 2.5 s of wall time, so such a cancel is usually reported unconfirmed ([eval.md](eval.md#redirect-at-lift-in-isaac-sim)). Drive cancels have the same 2.5 s limit.
- **Launcher: no braking window.** The probe declared one, but nothing in the backend refused a start after a stop. After `stop_activity` the launcher sends zero velocity for about 0.2 s; a drive's cancel now returns only once the launcher reports no base command and the odometry shows the base still (below 0.01 m/s and 0.02 rad/s), so no braking outlives the cancel, and the probe declares no braking. Unit-tested; the probe's drive is cancelled before its first velocity segment, so these runs did not exercise it.
- **Launcher: arms are not independent.** A `move_ee` goal for one arm preempts the running goal of the other (the launcher has one active goal), so the backend declares no independent probe and the check is skipped.
- **DDS: starts waited for the brake.** An arm goal started during the post-drive brake waited for the brake to end (1.8 s of wall time) and then ran; a new drive was accepted too. Both are now refused while the base brakes, as on the built-in simulator.

On DDS the probe is a straight line timed for 8.6 s of robot time on a minimum-jerk profile, so 0.4 s into it the left TCP had moved less than 1 mm: the drift check says little about stopping a fast arm there (for that, see the mid-reach cancel [above](#measured)). The conflict probe's drive ran 0.3 s of robot time before its cancel and moved the base back about 20 mm, brake included. Raw output of every run is kept outside the repository.

## Vision

`--objects vision` works on this backend as on the launcher's ([docs/vision.md](vision.md)). With `--camera teleimager:<host> --camera-calib <file>` (and, for the simulator's G1-D, `--wrist-calib` / `--wrist-calib-urdf`), each frame's geometry is computed from the calibration file and the URDF at the joints this driver reads on `rt/lowstate`, just before and just after the frame; a frame during which the camera moved more than 2 mm or 0.3° is refused. Each check goes to the trace (`snap`: the shift, the turn and both ticks). Nothing about the cameras is asked from the launcher then, and nothing falls back to it. Without `--camera-calib` the launcher gives the frame and its geometry, as before.

On 2026-12-17: apple 3/3 and tangerine 3/3 vision picks, the wrist estimate within 5.1 mm of the true centre, and the redirect demo picked the tangerine ([docs/vision.md](vision.md#dds-backend)). A vision pick took 116–119 s against 50–52 s on the launcher backend.

## What it does not do

- No real robot yet. Hardware mode has never run on one. A real G1 still needs at least gain ramps at takeover (the first command holds the measured pose at full gains) and a test on its real network interface, and the backend still asks the loopback launcher to release the arms and for objects at start, so it does not start without one.
- No collision avoidance (above).
- Only straight lines: a goal that is reachable, but not along a straight line from where the arm is, is refused.
- The lift is not driven; the waist is held where it is.
- The base has no obstacle detection, and `rt/cmd_vel_no_limit` has none either ([above](#base)).

## URDF and license

The URDF is not part of this repository. The simulator ships it at `assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf` (in `unitree_sim_isaaclab`). The Hugging Face dataset it comes from, `unitreerobotics/unitree_sim_isaaclab_usds`, declares the Apache-2.0 license; we have not checked the license of every file inside it, so pass the file with `--urdf` rather than copying it here.

The kinematics were checked against the launcher: forward kinematics from the joint angles the simulator reports matched the launcher's end-effector poses within 0.5 mm and 0.18° over four recorded poses (`src/dds/testdata/launcher_poses.json`; the test runs when `EFFERENT_G1D_URDF` points at the URDF).
