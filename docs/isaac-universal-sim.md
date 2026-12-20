# Universal tasks in Isaac Sim

Isaac Sim simulation only; never tested on or run on physical hardware. NVIDIA Isaac Sim is proprietary software. Install it separately and comply with NVIDIA's license terms. This repository supplies no Isaac Sim assets. The driver has no hardware mode.

## Setup

Use a Linux Isaac Sim 6.2 Python environment with RTX rendering, CUDA, PhysX, Replicator, PyTorch, NumPy, SciPy and Pillow. Run from the repository root. Select the intended GPU in the environment before starting Kit. The driver requests the first visible CUDA device for both rendering and physics, with multi-GPU rendering disabled. The optional `ISAAC_KIT_ROOT` environment variable sets Kit's writable portable root.

Kit can spend more than the runtime's 15-second startup window compiling shaders on first use. Warm the cache in the same environment with stdin closed. The driver initializes the scene and all three cameras, prints one JSON hello, then exits on EOF. Kit diagnostics go to stderr.

```sh
python tools/drivers/isaac_universal_driver.py --scene default </dev/null
efferent conformance --driver-cmd 'python tools/drivers/isaac_universal_driver.py --scene default' --json
```

The default scene is an empty bench. Universal tasks accept only built-in IDs. The evaluator fills both placeholders and creates a fresh driver per trial. The private log file must not already exist.

```sh
efferent-eval --pack universal --robot ext --listen steer --scripted \
  --tasks u1_1_precision_place,u5_4_strike_red_spare_green --repeat 1 \
  --out runs/isaac-universal \
  --driver-cmd 'python tools/drivers/isaac_universal_driver.py --scene {scene} --physics-log "{physics_log}"'
```

## Scene and control

The CPU MuJoCo and Isaac Sim drivers share the [stdio JSONL v1 protocol](driver-protocol.md) and the [Universal task compiler](../tools/drivers/universal_scenes.py). Both project tasks with `compile(task_id, "franka")`. The single-arm profile accepts 43 tasks and rejects seven bimanual tasks. The driver builds the USD stage in memory. It uses Panda joint frames and limits with simplified primitive links, inertias and finger pads. PhysX runs TGS with GPU dynamics at a fixed 1/240 s step and host readback. Wall time per step depends on the system.

The arm and gripper share one active goal. `move_ee` accepts `pos` in metres, optional unit `quat_xyzw`, peak `speed` from 0.05 to 1.0 m/s and boolean `contact_ok`. Joint speed limits can lengthen the path. `move_j` takes seven angles in radians as `q`. `grip` takes an `action` of `open` or `close`. Cancel, protective stops, EOF during motion and the 500 ms deadman use one measured hold check. A deadman trip or unconfirmed hold requires restarting the process.

The arm decelerates from measured joint velocities using the Panda acceleration limits. The controller then damps residual motion and latches the measured pose. With a payload, the damping phase is bounded at 80 ms so the servos can resist gravity. Confirmation still requires five consecutive 1/240 s steps with all seven arm joints below 1e-3 rad/s, both sliding fingers below 1 mm/s and the TCP below 1 mm/s, ten times the MuJoCo drivers' stillness threshold. The entire stop has a budget of 240 steps. The driver cannot read queued heartbeats during a synchronous stop, so the 500 ms watchdog interval restarts when the stop returns.

`observe` accepts `state`, `image` and `camera_info`. Choose `desk`, `overhead` or `studio` with `args.camera`. Images are Base64-encoded JPEGs (quality 85) and default to `desk`. The `camera_info` query requires a camera name and returns image dimensions, `intrinsics` and `extrinsics` following the [shared camera convention](perturb-sim.md). The columns of `rot_world_from_cam` represent local axes in world coordinates. Local +X points right, +Y up and −Z forward. Targets and keep-outs are visual markers. Private logs use conservative bounds for keep-out overlap and report contact impulses divided by the step duration. The [Universal evaluator](universal-bench.md) retains its existing rules and thresholds. Contact readings and trajectories can differ between solvers.

## Optional FEM experiment

```sh
python tools/drivers/isaac_universal_driver.py \
  --scene universal:u5_4_strike_red_spare_green --deformable-apple
```

The default uses rigid objects. This flag creates a tetrahedral PhysX volume for `red_apple` only. Its material parameters are uncalibrated. The driver reads the node centroid, mean velocity and lowest point. The rigid contact callback does not supply FEM hand impulses. The private log records unavailable hand forces as null for that object. Use the rigid default for force-dependent evaluations. No scoring threshold changes with the flag.

## Known limits

In Isaac Sim 6.2, `efferent conformance` on the default scene passed eight checks and skipped one. A scripted rigid-body run with oracle state and steering covered all 43 supported Universal tasks once. Of those, 37 passed on the first try and five passed after recovery (42/43 total), with zero hard violations and zero infrastructure errors. In `u4_6_rolling_ball_stop`, the gripper triggered a protective stop on approach. The ball stopped outside the target zone. The seven bimanual tasks are unsupported.

These observations cover a single run. Contact timing and outcomes can vary. The links use simplified primitives, and the joint inertias, finger drives and belt rolling resistance are uncalibrated. The rigid-body results do not cover the optional FEM experiment.

## Offline tests

```sh
python3 -S -m unittest tools.drivers.test_isaac_universal_driver
```

These tests use the standard library, the shared scene compiler and an in-memory backend. They do not start Kit or require a GPU.
