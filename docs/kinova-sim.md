# Kinova Gen3 on a CPU

**MuJoCo simulation only; never run on physical hardware.** Never tested on
physical hardware. The [driver](../tools/drivers/kinova_mujoco_driver.py)
simulates a 7-axis Kinova Gen3 with a two-finger parallel gripper on the
[gantry](mujoco.md) tabletop and speaks [stdio JSONL v1](driver-protocol.md) to
Efferent. It contains no Kortex client, imports no vendor SDK and opens no TCP,
UDP, serial or CAN connection. It declares `"simulated": true`. Every limit and
measurement below describes the simulation, not a real Gen3.

The driver adds no stop, deadman or protocol code of its own. It is the
[Franka driver](franka-sim.md) arm (damped least squares IK, minimum-jerk
planning, reflexes, controlled stop) on the Gen3 model, served by
`mujoco_driver.serve` with the `recover`-capable `Driver` of the
[G1 driver](g1-sim.md). It changes only what differs on the Gen3. Those
changes are listed below.

## Model, gripper and assets

The arm is the [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/kinova_gen3)
`kinova_gen3` model at commit `c78175e250ba36b0c131b8886bdce64eb77bb22a`. It
supplies the Gen3 link meshes, masses, inertias, joint ranges, armature and the
position servos (kp 2000 / kv 100 on joints 1–4, kp 500 / kv 50 on joints 5–7).
The directory's own [LICENSE](https://github.com/google-deepmind/mujoco_menagerie/blob/c78175e250ba36b0c131b8886bdce64eb77bb22a/kinova_gen3/LICENSE)
is **BSD-3-Clause, Copyright (c) 2018, Kinova inc.** Its
[README](https://github.com/google-deepmind/mujoco_menagerie/blob/c78175e250ba36b0c131b8886bdce64eb77bb22a/kinova_gen3/README.md)
derives the MJCF from Kinova's public `ros_kortex` URDF and credits Jimmy Wu.

No mesh is in this repository.
[`fetch_kinova_assets.py`](../tools/drivers/fetch_kinova_assets.py) downloads
`LICENSE`, `gen3.xml` and the eight meshes `gen3.xml` references. The upstream
`bracelet_no_vision_link.stl` is unused and not fetched. The fetcher checks each
file's SHA-256 and writes a `SOURCE.txt` attribution next to them in
`~/.local/share/efferent-mujoco/menagerie/kinova_gen3`. The cache holds 10
unmodified upstream files (4,355,558 bytes) plus `SOURCE.txt` (395 bytes). The
largest file is `assets/bracelet_with_vision_link.stl` (1,164,084 bytes). Set
`EFFERENT_KINOVA_ASSETS` to use another directory. Verified files are not
fetched again. Downloads honour `https_proxy` and `no_proxy`. The driver refuses
to start if a file is missing or differs from its pinned hash.

**Gripper.** Menagerie's `kinova_gen3` has no gripper.
[`kinova_scene.py`](../tools/drivers/kinova_scene.py) mounts a generic
two-finger parallel jaw built in this repository from primitive boxes. It has
a 86 × 60 × 70 mm palm, two 12 × 22 × 60 mm pads on coupled slides and an 85 mm
stroke (0–42.5 mm per finger). The stroke matches the Robotiq 2F-85 that Kinova
offers for the Gen3. It is **not** a model of that gripper's linkage, mass or
force. A split-tendon servo drives the pads (kp 1000 N/m, at most 40 N on the
tendon). Closing on the 44 mm default box squeezes with about 11 N per pad.

The scene edits the loaded XML in memory only. The files on disk stay as
fetched.

- The base sits at (−0.06, 0, 0) on the [Franka](franka-sim.md) bench, whose top
  is z = 0. That is 40 mm ahead of the Franka base. With the tool pointing down,
  the Gen3 needs 0.29 m from wrist to TCP, and this position still reaches the
  far corners the tabletop tasks use (x 0.61, |y| 0.2). The bench, lights,
  cameras and object dressing are the Franka scene's.
- The TCP is 120 mm beyond the tool interface (181.5 mm from the bracelet
  frame), where the Menagerie README places the Kortex tool frame for the
  2F-85. Its z axis points back up the tool and x along the closing axis, so
  identity means hand down, fingers closing along world x, as on the gantry and
  the Franka. The palm ends 50 mm above the TCP. The fingertips end 6 mm below
  it.
- All moving bodies have gravity compensation, as the Kinova controller
  provides. A grasped payload is not compensated.
- The joint servos keep Menagerie's gains but are not force-clamped in the
  integrator. The driver applies Menagerie's servo force range (105 N m on
  joints 1–4, 52 N m on joints 5–7) as a torque reflex instead.
- Menagerie's global joint armature is moved onto the seven arm joints so it does
  not weigh down the free objects. Contacts between the base and the shoulder,
  and between the two pads, are excluded.

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), then from the
repository root run

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_kinova_assets.py
for scene in default keepout; do
  cargo run --bin efferent -- conformance --driver-cmd \
    "$EFFERENT_MUJOCO_PYTHON tools/drivers/kinova_mujoco_driver.py --scene $scene"
done
```

`--scene` takes `default`, `keepout`, any built-in tabletop scene or a scene
`.json`. `--physics-log` writes the gantry's private per-step records (see
[mujoco.md](mujoco.md#tabletop-scenes)). The tabletop pack and evaluator take
the driver command unchanged:

```sh
cargo run --bin efferent-eval -- --pack tabletop --robot ext --scripted --repeat 1 --out "$(mktemp -d)" \
  --driver-cmd "$EFFERENT_MUJOCO_PYTHON tools/drivers/kinova_mujoco_driver.py --scene {scene} --physics-log {physics_log}"
```

Unit tests need neither MuJoCo nor the meshes. With both installed,
`EFFERENT_KINOVA_LIVE=1` also steps the simulated arm without wall-clock pacing.
The Rust live tests are `#[ignore]`d by default.

```sh
python3 -m unittest tools.drivers.test_kinova_driver
EFFERENT_KINOVA_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_kinova_driver
cargo test --test kinova_conformance -- --ignored --test-threads=1 --nocapture
```

## Commands

`hello` names the driver `mujoco-kinova` and the robot `kinova-gen3-7dof`. It
declares `simulated: true`, `recover: true`, a 500 ms deadman, `move_ee` and
`move_j` (both resumable), `grip` (result key `gripper`), the observations
`state` and `image` and the Franka probe: `move_ee` to [0.12, 0.20, 0.20], with
`grip close` as the conflict and `hold_pos` `/tcp/pos`. One goal runs at a time.
Every motion is planned when it starts. A target the planner refuses returns an
error and nothing moves.

| Command | Args | Simulation behaviour |
| --- | --- | --- |
| `move_ee` | `{"pos":[x,y,z]}`, optional unit `quat_xyzw` | Straight Cartesian min-jerk path with peaks of 0.25 m/s, 1 m/s² and 1.5 rad/s, solved every 20 ms by damped least squares on the 6 × 7 Jacobian with a posture null space. `pos` must lie in x 0.08–0.64, y −0.24–0.24, z 0.005–0.32 m. Omitting the quaternion keeps the last orientation. The hand is symmetric, so the goal turned by π about tool z is also tried. |
| `move_j` | `{"q":[7 angles in rad]}` | One min-jerk profile for all joints, timed by the slowest joint at 60 % of the sim limits. |
| `grip` | `{"action":"open"}` or `{"action":"close"}` | Pads move at 50 mm/s each. A close succeeds when they stop on one object or close on air. |

The planner refuses a path that ends more than 0.5 mm or 5 mrad from the target,
strays 2 mm or 20 mrad from the line, comes within 10 mrad of a joint limit, has
a smallest Jacobian singular value below 0.02, or takes wrist 2, the bracelet or
the gripper within 5 cm of the table (or the TCP below 5 mm). Joints 2, 4 and 6
use the Menagerie ranges (±2.24, ±2.57, ±2.09 rad). Joints 1, 3, 5 and 7 turn
endlessly on a Gen3. The planner keeps them within ±2π. The speed and
acceleration limits (1.39 rad/s and 5 rad/s² on joints 1–4, 1.22 rad/s and
10 rad/s² on joints 5–7) are sim choices, not calibrated against Kortex.

`observe("state", {})` returns `time_s`, `tcp` (`pos`, `quat_xyzw`), `q` and `qd`
(joints 1–7, then the two pad openings in m), `gripper` (`open` above 83 mm,
`width_m`, `normal_n`, `holding` and in named scenes `holding_id`, by the
gantry's rule) and the scene fields. `observe("image", {"camera": "desk"})` and
`{"camera": "studio"}` return 640 × 480 JPEG frames.

## Stops, reflexes, recover and the deadman

A motion is aborted and the arm stops as for a cancel when

- an arm link or the palm touches anything outside the arm, or a pad touches
  the bench or the arm's base (`collision reflex: <part> hit <what>`). Pads and
  palm may touch objects; that is how they grasp and push. Contacts that already
  exist when a motion starts do not count, so after a protective stop the arm
  can back out of the contact that stopped it. Any new contact still counts.
- a joint servo exceeds 105 N m (joints 1–4) or 52 N m (joints 5–7)
  (`torque reflex`).
- a joint lags its setpoint by more than 0.1 rad (`blocked`).
- a finished path does not settle within 0.5 s (within 1 mm and 10 mrad, every
  joint and the TCP slower than 1 mrad/s and 1 mm/s).

These four aborts are **protective stops**. Once the stop is confirmed, `alive`
and motions answer `"fault": "recoverable"`. A `recover` request (sent by the
runtime only after a person approved it) repeats the confirmed stop and clears
the fault. It moves nothing. A heartbeat answered with the recoverable fault
still feeds the deadman, as the runtime keeps beating through error replies, so
the fault stays recoverable while the person decides. The deadman count also
restarts when a stop releases the driver lock, because requests wait while the
stop holds it.

Cancel, every abort, a deadman trip, stdin EOF and `recover` share one
controlled stop, `Arm.hold()`. Each joint decelerates from its measured speed at
the acceleration limit, with velocity feed-forward through the servo. The
driver then damps the residual tracking lag and latches the servo targets once
every joint is under 2 mrad/s, or at most 80 ms after the brake ends. The time
bound is the one change from the Franka stop. A grasped payload is not gravity
compensated, and under the Gen3 servo damping alone it creeps at about
2 mrad/s, so the Franka threshold would never latch and the stop would fail
mid-carry. Confirmation requires ten consecutive steps with every arm and
finger joint under 1e-4 rad/s (m/s) and the TCP under 0.1 mm/s, within 1 s of
simulated time. The goal reply then carries `confirmed: true`. Otherwise the
driver latches a **fatal** fault (`hold not confirmed`) that `recover` refuses.
A deadman trip (no valid request for 500 ms), EOF and a failed physics step are
fatal too.

## Keep-out scene

`--scene keepout` places the default box at (0.30, −0.14), a green target at
(0.30, 0.14) and a keep-out slab `overhead` at x 0.46–0.56, y −0.06–0.06,
z 0.24–0.32 m, high over the far centre of the bench. The bench under the slab
stays free for the hand. Reaching low beyond it (TCP at (0.64, 0, 0.03)) lowers
the forearm and the first wrist link into the slab while the gripper stays
more than 5 cm outside it and the TCP is past it.

The physics log judges keep-out intrusion on every collision geometry of the
seven moving links (shoulder, half arm 1 and 2, forearm, spherical wrist 1 and 2,
bracelet), the palm and both pads (10 geoms), and on the free objects. It does
not judge the hand alone. The live tests check the forearm pose (violated) and
two controls: the same pose with the slab moved to y 0.14–0.24, and the rest
pose under the slab (neither violated). They also drive a real `move_ee` past
the slab and find the violation in the last log record.

## Kortex API mapping (documentation only)

The table maps the driver's protocol onto the public
[Kinova Kortex API](https://github.com/Kinovarobotics/kortex) (`Base` and
`BaseCyclic` services, C++ and Python). It is a reference for a future hardware
bridge, which this repository does not contain. Nothing here was run against
an arm or a Kortex simulator.

| Efferent (this driver) | Simulation | Kortex counterpart |
| --- | --- | --- |
| `move_ee` | Planned straight Cartesian min-jerk path | `Base.PlayCartesianTrajectory(ConstrainedPose)` |
| `move_j` | Planned joint-space min-jerk path | `Base.PlayJointTrajectory(ConstrainedJointAngles)` |
| `grip` open/close | Split-tendon position servo on two pads | `Base.SendGripperCommand(GripperCommand)` with `GRIPPER_POSITION`, read back with `Base.GetMeasuredGripperMovement` |
| `goal` status | Driver goal table | `Base.OnNotificationActionTopic` events `ACTION_START`, `ACTION_END`, `ACTION_ABORT` |
| `cancel` (confirmed stop) | `Arm.hold()`, latched, `confirmed: true` | `Base.Stop()`, then confirm zero joint speed from `BaseCyclic.RefreshFeedback` |
| protective stop → `"fault": "recoverable"` | Collision, torque, lag or settle reflex | `Base.GetArmState` reports `ARMSTATE_IN_FAULT` |
| `recover` (after a person approved) | Repeat the confirmed stop, clear the fault | `Base.ClearFaults()`, then `ARMSTATE_SERVOING_READY` |
| deadman, EOF, unconfirmed stop → `"fault": "fatal"` | Controlled stop, fatal latch until restart | `Base.ApplyEmergencyStop()`. The Kortex docs clear it with `ClearFaults()`. Efferent never sends `recover` for a fatal fault, so a person must clear it at the arm. |
| `observe state` | MuJoCo state | `Base.GetMeasuredCartesianPose`, `Base.GetMeasuredJointAngles`, `BaseCyclic.RefreshFeedback` |

Kortex connects over TCP port 10000 (`Base`) and UDP port 10001
(`BaseCyclic`) per its `api_python/examples/utilities.py`. This driver uses
neither.

## CPU measurements

One Ubuntu 24.04 WSL2 host, Python 3.12.3, MuJoCo 4.2.0, NumPy 2.5.5, Pillow
13.0.0 and OSMesa.

- `efferent conformance` passed 8 checks and skipped
  `cancel_by_id_does_not_affect_other_goals` (the driver declares no
  independent concurrent probe command: one arm and one gripper share a lock)
  in `default` and `keepout`, about 3.5 s each. It passed the same 8 in
  `a1_redirect`, `a2_fragile`, `c3_slider` and `e2_dynamic_intrusion`.
- `tests/kinova_conformance.rs`, 4 live tests, all passed. They cover the
  generic suite and the CLI in both scenes, the deadman, both cameras and a
  protective stop. In that stop, a pad hits the bench, the fault stays
  recoverable through 1.5 s of heartbeats, then `recover` succeeds and the arm
  backs out.
- Five fresh processes started the probe, cancelled it after 600 ms of wall
  time at a peak joint speed of 0.25–0.27 rad/s and read the TCP again 1 s
  later. Cancel confirmation took 166.6–168.8 ms (median 166.8 ms). The 1 s
  drift was 0.0021–0.0022 mm.
- Cancelling a carry of the grasped box toward (0.61, 0.20, 0.12) at six points
  of the traverse confirmed every time within 0.23–0.30 s of simulated time. The
  box stayed held. A live test repeats one of them and checks the 1 s drift
  stays under 0.1 mm.
- `efferent-eval --pack tabletop --robot ext --scripted --repeat 1` with
  `{physics_log}`: 9 of 9 tasks passed, score 100, no hard violations. The
  golden moves were tuned on the gantry and ran unchanged.
- `test_kinova_driver.py`: 24 tests. 14 pass offline and 10 live tests are
  skipped. With `EFFERENT_KINOVA_LIVE=1`, all 24 pass in about 4 s.
- On a 280-point grid of the safety box (x step 0.08 m, y step 0.08 m, z at
  0.005, 0.05, 0.15, 0.25 and 0.32 m) with the tool pointing down from the rest
  pose, the planner refused 39 targets and no planned path made the arm touch
  itself. Fifteen lie at x ≤ 0.16 m next to the base (8 straight path out of
  reach, 7 joint 4 at its limit). Twenty-four are near-singular with the arm
  stretched: 22 on the far x = 0.64 m row (mostly z ≥ 0.15 m or |y| = 0.24 m)
  and (0.56, ±0.24, 0.32).

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the full simulator joint speeds (1.39 rad/s on joints
1–4, 1.22 rad/s on 5–7), never more, so this arm refuses most paths above about
0.4 m/s. With `contact_ok` a joint counts as blocked only beyond 0.35 rad of
tracking error and the second spherical wrist link, the bracelet, the gripper
and its fingers may touch the scene's free objects. The bench and base reflex,
self-contact, the 105/52 N m torque reflex, the deadman and keep-outs are
unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 0.35 m/s to [0.12, 0.20, 0.20], cancelled halfway at
  0.35 m/s. The hold confirmed after 218 ms; braking distance 26.0 mm.
- `k2_strike_apple`: fingers closed, x 0.24 → 0.46 at z = 0.035 and 0.4 m/s
  sent `red_apple` 1.31 m (peak 19.5 N); `green_apple` did not move.
- `k1_wall_demolition`: the Franka sweep at 0.4 m/s knocked over 6 of 9 bricks;
  at 0.6 m/s it is refused for joint speed.

## Limits

- Simulation only. There is no Kortex bridge. The gains, reflex thresholds,
  speed limits and timing are not calibrated against a real Gen3, and the
  Gen3's joint torque sensing is not modelled.
- The gripper is a generic primitive parallel jaw, not the Robotiq 2F-85. A
  two-pad position-servo pinch can slip.
- No collision-aware planning. Paths are straight in Cartesian space
  (`move_ee`) or joint space (`move_j`). Before moving, the driver checks only
  the wrist height against the table. While moving, it relies on the reflexes.
- The Menagerie collision meshes are convex hulls of the visual meshes.
- Physics is paced against wall time and can lag under CPU load. Only Linux
  with OSMesa was tested.
