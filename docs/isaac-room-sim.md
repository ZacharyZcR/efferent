# Room Tidy in Isaac Sim 6.2

**Isaac Sim simulation only, never tested on or run on physical hardware.**

The [room driver](../tools/drivers/isaac_room_driver.py) currently uses a
**kinematic planar base and kinematic torso lift** (logging
`kinematic_base: true`). It loads the same six seeded [layouts](room-tidy-sim.md)
with multi-part furniture (`room_scenes.FURNITURE`/`DRAWER`), floor-level
walkway items (`z = 0`), and `set_torso` lift (`0.0–0.70 m`), and speaks the
same stdio JSONL v1 protocol as the mobile G1 driver. The
[Room Tidy evaluator](room-tidy-bench.md) reads the same private evidence
stream.

## Setup and launch

Use a Linux Isaac Sim 6.2 Python environment with RTX rendering, Replicator,
NumPy, SciPy, Pillow and MuJoCo. Select an available CUDA device before
starting Kit. Run these commands from the repository root in that environment.

```sh
python tools/drivers/fetch_g1_assets.py
python tools/drivers/isaac_room_driver.py --warmup
efferent conformance --driver-cmd 'python tools/drivers/isaac_room_driver.py --scene default' --json
```

The asset fetcher checks the pinned SHA-256 for every file in the G1
cache. Set `EFFERENT_G1_ASSETS` to override the cache directory. A missing,
unreadable or mismatched file switches the whole robot to a primitive
surrogate. The driver reports `collision_geometry` as `menagerie_mesh` or
`primitive_fallback` on stderr, in the greeting, and in every line of the
private log. No mesh download occurs during startup.

Warm up once after changing the GPU, Kit cache or asset settings.
`--warmup` builds the furnished R6 scene, renders all three RGB and
depth products and exits before starting the protocol or watchdog. Keep
`ISAAC_KIT_ROOT` consistent across launches if using a portable Kit cache.
After warmup, three fresh processes in mesh mode took 12.00 s, 11.57 s
and 11.09 s from launch to the first complete hello line for `default`
with nominal physics. The host startup deadline remains 15 s.

For evaluation, pass this command template to `efferent-eval` with the
[Room Tidy options](room-tidy-bench.md#running-a-trial).

```sh
--driver-cmd 'python tools/drivers/isaac_room_driver.py --scene {scene} --seed 0 --physics-log {physics_log}'
```

For an individual session use `default` (R1) or `room:<task_id>`.
The seed defaults to zero. The optional `--visual-dr` flag varies the
lighting, wood tint and roughness using the seed. Compare runs at the same
seed and simulation steps. Changing the seed also changes the layout.
`--perturb nominal` is the default. The `mild` and `harsh` profiles use
the shared layout shifts, mass and friction variations, command and state
delays, and depth degradation. Arm servo dynamics differ across simulators.

## Motion and contact

The driver reuses the mobile G1 MJCF, forward and inverse kinematics,
path checks and joint limits. It prescribes the standing link poses in
PhysX. MuJoCo performs geometric intersection checks for kinematic links
against static furniture. PhysX runs the CPU TGS solver at 240 Hz for
the sliding fingers, drawer and free objects. Grasp feedback requires
opposing finger forces on the same body. Objects can slip during transit.
PhysX contact impulses projected onto the contact normal and divided by
the step duration supply the forces in the log.

The [station and frame conventions](room-tidy-sim.md#frames-and-reach)
apply. Give `move_ee` world coordinates. Both TCPs and all camera poses
are in the world frame. The planner checks each arm's safety box in the
base frame shifted vertically by the torso lift offset (`height_m - 0.70`).
A `drive` turns first, then translates. Limits per command are ±π/2 rad and
±0.5 m, with rates capped at 0.3 rad/s and 0.1 m/s. `set_torso` moves the
vertical carriage across `height_m` in `[0.0, 0.70]` m at up to 0.05 m/s
(`resumable: true`), and `state` exposes `torso` and `furniture` footprints.
`look_head` takes absolute mount-relative yaw in [−1, 1] rad and pitch
in [−0.8, 0.35] rad. Only one goal can run at a time.

Contact with furniture or an unheld item during travel or torso lift causes a
recoverable stop. The first nonzero drive or arm carry in R5 injects
one recoverable stop. Recovery requires host approval. After a goal,
cancel or stop, the driver stops the base, torso lift and head, decelerates
the arms and requires five consecutive quiet steps. The limits are
1e-3 rad/s for rotary joints and 1 mm/s for sliders and TCPs, ten
times the mobile MuJoCo driver's tolerances. A failed hold or 500 ms
of host silence latches a fatal stop. The synchronous post-goal hold
refreshes the receive clock on completion. An idle image or depth read
also refreshes it on return. A read during motion cannot extend the
watchdog.

## Cameras and evidence

Request `image`, `depth` or `camera_info` with a camera name of `head`,
`left_wrist` or `right_wrist`. The 640 × 480 RTX cameras follow the live
mounts. RGB uses JPEG. The shared depth codec returns PNG16 optical-axis
depth in millimetres with zero for holes. For a valid pixel (u, v) with
depth z in metres, transform the camera point
`[(u-cx)*z/fx, (cy-v)*z/fy, -z]` by `rot_world_from_cam`, then add
the reported origin. Keep the robot still between reads.

`--physics-log` requires a new file. The header records scene, seed,
perturbation, both base flags and geometry mode. The mobile logger
records poses, held IDs, drawer travel, per-object motion and peak
forces, collisions and high releases at every step. Keep these logs
private. Vision sessions must redact object truth and gripper identities.

## Known limits

- The wheeled chassis, torso lift and arm links are driven by kinematic
  targets in PhysX (`kinematic_base: true` in the private log); wheel
  traction, chassis tilt dynamics, arm torque tracking and payload-induced
  base motion are outside this compatibility release. The mobile MuJoCo
  driver's torque and tracking reflexes have no counterpart here; arm safety
  relies on the geometric collision checks and the hold. Kinematic links are
  not force-limited: hand contacts are logged and judged, and other robot
  contacts trigger a collision stop. The primitive fallback approximates the
  standing body and its clearance. The OmniGlass cup has a hollow visual shell
  and a solid collider. Round items use inscribed 32-sided convex hulls to
  stabilize opposing finger contacts. Small decorative details have no
  collision shapes.
- Mesh colliders use cooked convex hulls and the source model's primitive
  proxies. At the home pose, rays from 180 mm off the visual mesh origin
  along local link axes compared the first visual triangle hit with the
  first PhysX hit on the same link. Absolute differences were 0.43–0.79 mm
  for three left wrist yaw hits and 0.40–1.68 mm for four left elbow hits.
  A ray along local +X through the left hip roll link hit the hull
  51.29 mm before the visual surface. These samples do not bound the
  whole robot. A ray starting inside a hull has no comparable entry hit.
- Shader compilation and synchronous camera reads can stall the Kit
  main thread. A slow render during motion can trip the watchdog.

Run offline checks without launching Kit.

```sh
python3 -m unittest tools.drivers.test_isaac_room_driver
python3 -S -m unittest tools.drivers.test_isaac_room_driver
```
