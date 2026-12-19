# MuJoCo Flexiv Rizon 4

**MuJoCo simulation only; never run on physical hardware.** This driver is
mock-only: it was never tested on a physical Rizon 4, it declares
`"simulated": true`, it opens no network, CAN or serial connection and it
imports no Flexiv SDK. No number on this page was measured on hardware. The
[RDK mapping](#flexiv-rdk-mapping-documentation-only) below is documentation,
not code.

[The driver](../tools/drivers/flexiv_mujoco_driver.py) simulates a 7-axis
Flexiv Rizon 4 with a generic parallel gripper on the tabletop of the
[Franka driver](franka-sim.md). It speaks the [stdio JSONL v1](driver-protocol.md)
protocol with `"recover": true`, a 500 ms deadman and the gantry's scenes and
private physics log, so `efferent conformance`, `efferent run --pack tabletop`
and `efferent-eval --pack tabletop` accept it unchanged.

The driver adds no stop, deadman or protocol code of its own:

- `Arm` subclasses the Franka tabletop arm and inherits its damped least
  squares IK, minimum-jerk planning, servo interpolation, collision reflex and
  the confirmed `hold()`. It overrides only the model and limits (`__init__`,
  `classify`), the planning clearance check (`clear`) and the reflex thresholds
  (`step`).
- `Driver` is the xArm 7 driver's class (the G1 driver's typed faults,
  `recover` and deadman, with heartbeats kept alive during a protective stop),
  and `parse` is the Franka driver's.

## Model, assets and license

The arm is the [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/flexiv_rizon4)
`flexiv_rizon4` model (MJCF derived from Flexiv's URDF, see its README): link
meshes, masses, inertias, joint limits, armature and joint servo gains. The
meshes are not in this repository.
[`fetch_flexiv_assets.py`](../tools/drivers/fetch_flexiv_assets.py) downloads
17 files from the pinned commit `c78175e250ba36b0c131b8886bdce64eb77bb22a`
(`flexiv_rizon4.xml`, `README.md`, `LICENSE` and the 14 OBJ meshes it names;
4,030,531 bytes in total, the largest file `assets/link0/link0.obj` at
557,022 bytes), checks each file's SHA-256 and stores them with a
`SOURCE.txt` attribution in
`~/.local/share/efferent-mujoco/menagerie/flexiv_rizon4`. The OBJ files name
`material.mtl` libraries that MuJoCo does not read, so those are not fetched.
Set `EFFERENT_FLEXIV_ASSETS` to use another directory. Verified files are not
fetched again and downloads honour `https_proxy` and `no_proxy`. The driver
refuses to start if a file is missing or differs from its pinned hash.

License, as found in that directory: the model README says "This model is
released under an Apache-2.0 License". The directory's `LICENSE` file holds the
Apache License 2.0 text followed by a BSD license notice ("Software License
Agreement (BSD License)", naming Willow Garage, Inc.). Both are kept
unmodified in the cache next to `SOURCE.txt`.

[`flexiv_scene.py`](../tools/drivers/flexiv_scene.py) edits the loaded model in
memory only. The files on disk stay as fetched.

- The base sits at (−0.20, 0, 0) on the Franka bench, 0.10 m further back than
  the Panda: the Rizon 4 is shorter. From x −0.10 the planner refused 43 of
  280 grid targets of the reachable box, from x −0.25 it refused 33, from
  x −0.20 it refuses 11 (see [CPU measurements](#cpu-measurements)).
- **The Menagerie model has no end effector, so the driver mounts a generic
  parallel two-finger gripper** (not a Flexiv product) on the flange, which is
  81 mm along link 7 as in Flexiv's `flexiv_description`
  (`config/Rizon4/default_kinematics.yaml`). Its palm housing reaches 66 mm,
  its rubber pads 64–111 mm from the flange. The TCP is 107 mm from the flange,
  so the palm clears 41 mm above it as on the Franka hand. The fingers are
  coupled through a tendon servo that takes the opening per finger
  (0–0.04 m, kp 1000 N/m, at most 40 N); closing on a 44 mm block squeezes
  with about 11 N per finger.
- The joint servos keep Menagerie's gain ratios but each natural frequency is
  raised 3× (kp ×9, kv ×3, still critically damped). Menagerie tunes them to
  saturate at 10° of error (1.5–6 Hz), too soft for joint 1 with its
  3.17 kg m² rotor to track a min-jerk path within the 0.1 rad blocked limit.
- The joints' `actuatorfrcrange` clamps are removed, as the Franka driver
  removes its servo force limits: an implicit integrator still damps a clamped
  servo as if it were unclamped. The driver applies the torque limits as a
  reflex instead (below). Links already have gravity compensation in the
  model; the gripper gets it too. A grasped payload is not compensated.

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), then from the
repository root run

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_flexiv_assets.py
for scene in default keepout; do
  cargo run --bin efferent -- conformance \
    --driver-cmd "\"$EFFERENT_MUJOCO_PYTHON\" tools/drivers/flexiv_mujoco_driver.py --scene $scene"
done
```

Unit tests need neither MuJoCo nor the meshes. With both installed,
`EFFERENT_FLEXIV_LIVE=1` also steps the real arm without wall-clock pacing.
The Rust tests start real driver processes.

```sh
python3 -m unittest tools.drivers.test_flexiv_driver
EFFERENT_FLEXIV_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_flexiv_driver
cargo test --test flexiv_conformance -- --ignored --nocapture --test-threads=1
```

## Commands

`hello` names the driver `mujoco-flexiv` and the robot `flexiv-rizon4`. It
declares `move_ee` and `move_j` (both resumable), `grip` (result key
`gripper`), the observations `state` and `image`, `recover`, a 500 ms deadman
and the Franka probe: `move_ee` to [0.12, 0.20, 0.20] with `grip close` as its
conflict and `hold_pos` `/tcp/pos`. Commands, arguments, the safety box
x 0.08–0.64, y −0.24–0.24, z 0.005–0.32 m, the TCP frame, path timing
(0.25 m/s, 1 m/s², 1.5 rad/s peaks, 20 ms samples) and the IK acceptance
limits are those of the [Franka driver](franka-sim.md#commands). The Rizon 4
values differ:

- Joint limits are the `flexiv_description` soft limits
  (`config/Rizon4/joint_limits.yaml`), 0.0873 rad inside the hard limits.
- Joint speed: 30 % of 2.09 rad/s (joints 1–2), 2.44 rad/s (3–4) and
  4.89 rad/s (5–7), from the same file. That file gives no joint acceleration
  limit; the driver uses 10, 10, 12, 12, 20, 20, 20 rad/s², 30 % of it for
  planning and all of it for braking.
- The rest pose is solved for the TCP at [0.36, 0, 0.20] pointing down,
  starting from Flexiv's initial posture
  (`config/Rizon4/initial_positions.yaml`).
- Every 20 ms path sample is checked with MuJoCo's collision detection: the
  planner refuses a path that puts any arm, hand or finger geometry into the
  bench or the base, makes two non-adjacent arm parts touch, or takes the TCP
  below z 0.005 m. Fingers may touch objects. A refused target returns an
  error and nothing moves.

`observe("state", {})` returns `time_s`, `tcp`, `q` and `qd` (joints 1–7, then
the two finger openings), `gripper` and `box` or the scene fields, as the
Franka driver. `observe("image", {"camera": "desk"})` and
`{"camera": "studio"}` return 640 × 480 JPEG frames.

## Scenes

`--scene default` is the single box of the gantry. `--scene keepout` puts a
red block at (0.52, 0), a green target at (0.24, −0.16) and a keep-out volume
`hot` x 0.36–0.44, y 0.06–0.16, z 0.20–0.32 m. The rest pose is clear of it,
but a straight reach down to the block sweeps links 5 and 6 through it while
the hand stays more than 5 cm away. `--scene` also accepts the gantry's
built-in names and `.json` scenes, and `--physics-log` writes the gantry's
per-step records.

`keepout_geoms()` returns every collision geometry of links 1–7, the gripper
housing, the palm and both fingers (not the fixed base), so the physics log
judges keep-out intrusion on the whole moving arm. A live test poses the arm
over the block and checks that the hand geometries are more than 5 cm from the
zone, that exactly links 5 and 6 overlap it and that the log reports a
violation; the same zone mirrored to −y is not violated.

## Stops, faults and recover

A motion is aborted as a protective stop, and the arm stops as for a cancel,
when

- an arm link, the gripper housing or the palm touches anything outside the
  arm, or a finger touches the bench or the base (`collision reflex`). Fingers
  and the palm may touch objects.
- an arm servo exceeds the `flexiv_description` torque limit, 123 N m on
  joints 1–2, 64 N m on 3–4 or 39 N m on 5–7 (`torque reflex`).
- a joint lags its setpoint by more than 0.1 rad (`blocked`), or a finished
  path does not settle within 0.5 s.

Cancel, a protective stop, a deadman trip, a physics error and stdin EOF all
use the Franka arm's single `hold()`: each joint decelerates from its measured
speed at the full acceleration limit, the servos latch where the arm stops,
and confirmation needs ten consecutive steps with every arm and finger joint
under 1e-4 rad/s (m/s) and the TCP under 0.1 mm/s within 1 s of simulated time.

A confirmed protective stop latches `"fault": "recoverable"`: `alive`, `start`
and `observe` fail until `recover`, which repeats the hold and clears the fault
only if it confirms again; `recover` never starts a motion. Heartbeats answered
with the fault keep the deadman alive. An unconfirmed hold, a deadman trip, a
physics error or EOF latch `"fault": "fatal"`, which `recover` refuses until
the driver restarts.

## Flexiv RDK mapping (documentation only)

What a hardware driver would call in Flexiv's
[RDK](https://github.com/flexivrobotics/flexiv_rdk) (Apache-2.0), read from
`include/flexiv/rdk/robot.hpp` and `gripper.hpp` at commit `117b5338`
(2026-12-18). Nothing in this repository calls the RDK.

| Protocol | Flexiv RDK | Notes |
|---|---|---|
| `alive` | `Robot::operational()`, `fault()`, `estop_released()`, `recovery()` | `operational()` is true in READY or reduced state. |
| `move_ee` | `SwitchMode(Mode::NRT_CARTESIAN_MOTION_FORCE)`, then `SendCartesianMotionForce()` | Deprecated in favour of `ExecuteNrtCmd()` with an `NrtCartesianCmd` (`pose_d`, `max_linear_vel` 0.5 m/s by default, ...). Pure motion control unless `SetForceControlAxis()` enables force axes. |
| `move_j` | `SwitchMode(Mode::NRT_JOINT_POSITION)`, then `SendJointPosition()` | Deprecated in favour of `ExecuteNrtCmd()`. |
| `grip` | `Gripper::Move(group, width, velocity, force_limit)` or `Gripper::Grasp(group, force)` | After `Gripper::Enable(group, name)`. |
| `cancel` | `Robot::Stop()` and `Gripper::Stop(group)` | `Stop()` blocks until the robot comes to a complete stop and leaves it in `Mode::IDLE`. |
| `recover` | `Robot::ClearFault(timeout_sec)` | A minor fault should clear within 3 s and a critical one within 30 s; clearing a critical fault without a power cycle needs a dedicated device that older models may lack. The robot stays in `Mode::IDLE` afterwards and needs `SwitchMode()` before the next motion, which this protocol leaves to the next `start`. |
| deadman / EOF | the driver itself calls `Robot::Stop()` | The deadman is this protocol's, kept by the driver process. |
| `"fault": "fatal"` | `estop_released() == false`, `recovery() == true`, a critical fault `ClearFault()` cannot clear, a lost connection | Recovery state needs Flexiv Elements. |
| `"fault": "recoverable"` | `fault() == true` that `ClearFault()` clears | |
| collision / torque reflex | no one-to-one call | The nearest settings, `SetMaxContactWrench()` (Cartesian modes) and `SetMaxContactTorque()` (joint impedance modes), cap contact force rather than stop the robot. |

## CPU measurements

One Ubuntu 24.04 WSL2 host, Python 3.12.3, MuJoCo 4.2.0 and OSMesa.

- The driver sent `hello` 1.26–2.96 s after launch, median 1.50 s (5 launches).
  Planning a motion took 20–80 ms.
- `efferent conformance` passed `hello`, `unknown_goal_fails_closed`,
  `unsupported_command_fails_closed`, `cancel_confirms_hold`,
  `cancel_hold_drift`, `busy_or_braking_refuses_conflicts`, `deadman_latch`
  and `deadman_stop` in `default` and `keepout` (about 4 s each). It skipped
  `cancel_by_id_does_not_affect_other_goals` because the driver declares no
  independent concurrent probe command: one goal runs at a time.
- Five fresh processes started the probe, cancelled it after 600 ms at a peak
  joint speed of 0.32–0.35 rad/s and read the TCP again 1 s later. Median
  cancel confirmation was 384.7 ms (max 385.0 ms) and the largest drift
  0.0019 mm.
- Five fresh processes picked the default box at z = 35 mm, lifted toward
  z = 0.28 m and cancelled after 600 ms at 0.42–0.49 rad/s. Every box stayed
  held. Median confirmation was 298.5 ms (max 298.7 ms) and the largest 1 s
  drift 0.0020 mm.
- On the Franka driver's 280-point grid of the safety box (x step 0.08 m,
  y step 0.08 m, z at 0.005, 0.05, 0.15, 0.25 and 0.32 m, tool pointing down
  from the rest pose) the planner refused 11 targets, all at x = 0.08 m: eight
  where joint 4 would reach its soft limit and three where the straight path
  leaves reach.

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the full `flexiv_description` joint speeds, never more.
With `contact_ok` a joint counts as blocked only beyond 0.35 rad of tracking
error and link 6, link 7, the hand and the fingers may touch the scene's free
objects. The bench and base reflex, self-contact, the Rizon 4 torque reflex,
the deadman and keep-outs are unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 1.0 m/s to [0.12, 0.20, 0.20], cancelled halfway at 0.92
  m/s. The hold confirmed after 374 ms; braking distance 86.4 mm.
- `k1_wall_demolition`: the Franka sweep (z = 0.085) at 0.6 m/s knocked over 7
  of 9 bricks with no reflex; peak contact 22.9 N.
- `k2_strike_apple`: the Franka strike at 0.7 m/s sent `red_apple` 1.98 m (peak
  32.2 N); `green_apple` did not move.

## Limits

- Simulation only. There is no Flexiv RDK bridge, and the gains, reflex
  thresholds, acceleration limits and timing are not calibrated against a real
  Rizon 4. The gripper is generic, not a Flexiv Grav or any other product.
- No collision-aware planning. Paths are straight in Cartesian space
  (`move_ee`) or joint space (`move_j`) and are refused, not rerouted, when a
  sample touches the bench, the base or the arm itself; free objects are left
  to the reflexes.
- In the shared protocol driver the deadman keeps counting while a protective
  stop holds the arm under the driver lock. When that hold takes longer than
  the deadman window, as when the palm is pressed onto a block (about 0.6 s),
  the next watchdog check latches `"deadman timeout"` and the protective stop
  becomes fatal. This errs on the safe side but makes `recover` unreachable in
  that case. The live unit test covers `recover` by calling the stop directly.
- Physics is paced against wall time and can lag under CPU load. Only Linux
  with OSMesa was tested.
