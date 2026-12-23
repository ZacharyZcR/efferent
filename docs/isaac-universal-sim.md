# Universal tasks in Isaac Sim

Isaac Sim simulation only. Never tested on or run on physical hardware. NVIDIA Isaac Sim is proprietary software. Install it separately and comply with NVIDIA's license terms. This repository supplies no Isaac Sim assets. The driver has no hardware mode.

## Setup

Use a Linux Isaac Sim 6.2 Python environment with RTX rendering, CUDA, PhysX, Replicator, PyTorch, NumPy, SciPy and Pillow. Run from the repository root. Select the intended GPU in the environment before starting Kit. The driver requests the first visible CUDA device for both rendering and physics, with multi-GPU rendering disabled. The optional `ISAAC_KIT_ROOT` environment variable sets Kit's writable portable root.

For optional Panda visual and collision meshes, run `python tools/drivers/fetch_franka_assets.py` once with network access. The driver itself reads only the local cache at `~/.local/share/efferent-mujoco/menagerie/franka_emika_panda` or the directory named by `EFFERENT_FRANKA_ASSETS`. The directory must contain `panda.xml` and `assets/`. The driver checks the pinned SHA-256 digest of each XML, OBJ and binary STL file before use. If a required file is missing or fails verification, the entire arm uses primitive colliders. Verified visual meshes remain visible when only the collision assets are unavailable. If the visual set is incomplete, the driver renders the primitives.

The top-level `collision_geometry` field in `hello`, each private physics log frame and the startup message on stderr identify the active geometry as `menagerie_mesh` or `primitive_fallback`. The private log also records `projected_finger_forces_n`, the signed joint forces in newtons for the left and right fingers, in that order. These are distinct from the contact forces in `normal_n`.

On first use, RTX shader compilation can exceed the runtime's 15-second startup window. Run `--warmup` once with the same GPU, Kit cache and asset settings as the driver. Fetch the Panda meshes first to include them in the warmup.

```sh
python tools/drivers/isaac_universal_driver.py --warmup
```

A temporary stage covers all PBR materials on the wooden bench, red and orange clay bricks, hollow glass cup, red and green apples with stems, and the Panda arm. Each camera (`desk`, `overhead`, `studio` and `wrist`) renders one RGB frame with matching depth. The driver prints a short status and exits without reading stdin or sending a protocol hello. Kit diagnostics go to stderr.

```sh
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

The CPU MuJoCo and Isaac Sim drivers share the [stdio JSONL v1 protocol](driver-protocol.md) and the [Universal task compiler](../tools/drivers/universal_scenes.py). Both load built-in tasks through `universal_scenes.load` with the `franka` profile. The single-arm profile accepts 43 tasks and rejects seven bimanual tasks. The driver builds the USD stage in memory. It uses Panda joint frames and limits with simplified inertias. In mesh mode, PhysX cooks a convex hull for each Menagerie collision mesh, including three separate pieces for link 5, the hand and each finger body. Each finger also uses the five boxes from `panda.xml`. The driver converts their half-extents to full dimensions and maps their centres into the corresponding sliding joint frame. Both modes use a finger friction coefficient of 1.5 and a contact offset of 1 mm per collider. PhysX runs TGS with GPU dynamics at a fixed 1/240 s step and host readback. Wall time per step depends on the system.

The arm and gripper share one active goal. `move_ee` accepts `pos` in metres, optional unit `quat_xyzw`, peak `speed` from 0.05 to 1.0 m/s and boolean `contact_ok`. Joint speed limits can lengthen the path. `move_j` takes seven angles in radians as `q`. `grip` takes an `action` of `open` or `close`. Cancel, protective stops, EOF during motion and the 500 ms deadman use one measured hold check. A deadman trip or unconfirmed hold requires restarting the process.

The arm decelerates from measured joint velocities using the Panda acceleration limits. The controller then damps residual motion and latches the measured pose. With a payload, the damping phase is bounded at 80 ms so the servos can resist gravity. Confirmation still requires five consecutive 1/240 s steps with all seven arm joints below 1e-3 rad/s, both sliding fingers below 1 mm/s and the TCP below 1 mm/s, ten times the MuJoCo drivers' stillness threshold. The entire stop has a budget of 240 steps. The driver cannot read queued heartbeats during a synchronous stop, so the 500 ms watchdog interval restarts when the stop returns.

Targets and keep-outs are visual markers. Private logs use conservative bounds for keep-out overlap and report contact impulses divided by the step duration. Contact readings and trajectories can differ between solvers.

## Tabletop clutter

The default bench and all single-arm Universal tasks accept [`--clutter none|light|dense`](clutter-sim.md). The default `none` leaves the stage, greeting and physics log unchanged. For the same Universal task, tier and integer `--seed` (default `0`), Isaac Sim and the MuJoCo Franka driver use the same initial layout. The two solvers can produce different trajectories.

Pass the flags inside `--driver-cmd` for evaluation. Use either enabled tier during warmup to include all clutter shapes and colours.

```sh
python tools/drivers/isaac_universal_driver.py --warmup --clutter dense
python tools/drivers/isaac_universal_driver.py --scene universal:u1_1_precision_place \
  --clutter dense --seed 7 --physics-log trial.physics.jsonl
```

Each item has one dynamic USD Xform. Its child boxes and cylinders provide the visible surfaces and colliders, leaving the mug handle open and the tray recessed. PhysX derives mass, centre of mass and inertia from the colliders at 650 kg/m³. Contacts, grasps and log entries use the parent object ID. The logged bottom follows the lowest rotated part. Keep-out checks use the conservative bounds of the whole item.

## Rendering and observations

The driver builds USD meshes in memory and generates albedo and roughness maps for the wooden bench, clay bricks and apple skins in a temporary directory. A dome and three directional lights illuminate the scene. The cup uses a hollow wall and the installed OmniGlass shader. The driver does not bundle mesh files or generated textures.

`--visual-dr` varies the intensity and colour temperature of the dome and three directional lights, the directions of the three lights, the tint and roughness of the bench and floor, and the placement of non-colliding background props. It is off by default. `--seed` takes an integer and defaults to 0. The visual sampler uses its own random stream. Neither this flag nor the depth profile changes joint control, masses, collision geometry or friction.

`observe` accepts `state`, `image`, `depth` and `camera_info`. Choose `desk`, `overhead`, `studio` or `wrist` with `args.camera`. RGB and depth default to `desk`. Images are Base64-encoded JPEGs at quality 85. The wrist camera is fixed to the last link and looks past the fingertips. `camera_info` requires a camera name and returns dimensions, intrinsics and the current extrinsics using the [shared camera convention](perturb-sim.md).

```jsonl
{"id":1,"op":"observe","what":"camera_info","args":{"camera":"wrist"}}
{"id":2,"op":"observe","what":"image","args":{"camera":"wrist"}}
{"id":3,"op":"observe","what":"depth","args":{"camera":"wrist"}}
```

The depth reply has the following shape, with the Base64 data abbreviated.

```json
{"id":3,"data":{"camera":"wrist","width":640,"height":480,"encoding":"png16","scale_m":0.001,"depth_png_base64":"..."}}
```

RGB and Replicator `distance_to_image_plane` use the same render product. The single-channel PNG contains unsigned 16-bit samples. Zero means no reading. Multiply a valid value by `scale_m` to get optical-axis depth `z` in metres. For pixel `(u, v)`, the point in camera coordinates is `[(u-cx)*z/fx, -(v-cy)*z/fy, -z]`. Multiply by `rot_world_from_cam` and add `pos` to obtain world coordinates. Local +X points right, +Y up and −Z forward. Separate requests can span physics steps during motion.

`--perturb nominal|mild|harsh` affects only depth in this driver. Both simulators use [depth.py](../tools/drivers/depth.py) for encoding and degradation. The noise depends on the seed and simulation step. Objects with `fragile` set or `color == "glass"` supply the mask through visible cup and shard instance IDs in the same frame. These are uncalibrated assumptions without hardware measurements.

| Profile | Gaussian standard deviation in metres | Holes on each side of a depth jump over 20 mm | Glass dropout |
| --- | --- | --- | --- |
| nominal (default) | 0 | 0 | 0% |
| mild | 0.002 × z² | 1 pixel | 85% |
| harsh | 0.005 × z² | 2 pixels | 100% |

## Optional FEM and glass experiments

```sh
python tools/drivers/isaac_universal_driver.py \
  --scene universal:u5_4_strike_red_spare_green --deformable-apple --physics-log apple.jsonl
python tools/drivers/isaac_universal_driver.py \
  --scene universal:u5_5_strike_by_glass --shatter-glass --visual-dr --seed 7
```

The default uses rigid objects. `--deformable-apple` creates a tetrahedral PhysX volume for `red_apple` only. The visual skin and stem follow its nodes. The private log records the centroid, speed of the mean node velocity, lowest point and `deform_strain` on each step. The latter is `max(0, 1 - min_extent / initial_extent)`, using the shortest axis of the node envelope and its unloaded reference. A value of 0.15 means 15% compression. The 0.12 threshold is an uncalibrated proxy for compression of either a target or a protected object. The rigid contact callback omits FEM hand impulses, so unavailable hand forces are null. Use the rigid default for force-dependent evaluations.

`--shatter-glass` is off by default. A cup can break only on an existing [glass rule](../src/eval/universal/rules.rs) violation. The thresholds are non-hand force above 6 N, tilt of at least 15°, or a centre below z = 0. Outside transfer tasks, positive hand contact or displacement of at least 25 mm also counts. The sliding task exempts forward travel along its prescribed segment until arrival within 5 mm. Reversal counts as drift.

On the first violation, the intact visual disappears and eight PhysX convex bodies inherit the cup motion plus an outward impulse and spin. The private log freezes the cup pose at failure and records `shattered: true` from that step onward. A broken cup always fails glass protection. Fragments collide with the bench and each other. They are isolated from the arm and scored bodies, which continue to interact with the original invisible collision proxy. This preserves the task contact model after failure.

## Known limits

Warmup does not guarantee a hello within 15 seconds. In one six-process check on an NVIDIA GPU workstation, all three wall launches met the deadline (12.2–12.8 s), but two of three glass launches exceeded it during first-frame rendering (16.2 s and 17.9 s; the third took 12.5 s).

In Isaac Sim 6.2, `efferent conformance` on the default scene passed eight checks and skipped one. A scripted rigid-body run with oracle state and steering covered all 43 supported Universal tasks once with the Menagerie mesh colliders and the recovery replay of #100. Of those, 34 passed on the first try and seven passed after recovery (41/43 total), with zero hard violations and zero infrastructure errors. An earlier run with the primitive colliders passed 42/43 (38 first try, four after recovery). On `7e6bae1` (after #111 skipped already-achieved wall breaches on recovery), a scripted rigid-body run with Menagerie mesh colliders passed 42/43 (33 first try, 9 after recovery, zero hard violations, zero infrastructure errors): only `u4_6_rolling_ball_stop` failed after a recoverable protective stop during `align`, while `u5_7_double_wall_clear` passed. In v0.15.0 (`0882862`), the default execution path is code-equivalent (only `#125` depth-hole hooks and `#130` `build_fragments`/`shatter` parameterization were extracted with unchanged defaults), confirmed by spot checks on `u2_2_glass_midair_letgo` (`--shatter-glass`), `u2_1_glass_transfer` (`--shatter-glass` plus byte-identical `hello`, `camera_info` and `depth` under `--perturb mild` vs `b5cd26b`), `u1_1_precision_place` and an A/B check on `u5_7_double_wall_clear`. The seven bimanual tasks are unsupported.

In `u4_6_rolling_ball_stop`, the scripted pick aims 73.5 mm ahead of the ball. With the mesh colliders, the right finger reached the rolling ball during descent at 1.679 s, while the ball was still 29.5 mm behind the TCP along x. The right finger's projected joint force reached 42.29 N, exceeding the 40 N limit and triggering a protective stop (41.54 N at 1.654 s with the primitive colliders). A retry hit the same limit. The ball came to rest near x = 0.274 m, short of `catch_zone` (x = 0.530–0.620 m).

In a MuJoCo comparison at 1.654 s, the ball positions differed by less than 1 mm, but the MuJoCo TCP was still 127 mm above the bench versus 53 mm in Isaac Sim. The ball reached the intended grasp point before the fingers closed in MuJoCo. The difference in approach timing determined when the gripper made contact.

In `u5_7_double_wall_clear`, the second sweep brings the left finger body into both upper bricks of wall B. Their near faces were at least 22.7 mm along the TCP's local +X, beyond the primitive pad (12 mm) but within the Menagerie finger hull (26.35 mm). The primitive colliders let these bricks pass through the rendered finger. The projected force reached 59.84 N and triggered the 40 N stop. After approved recovery the scripted controller repeats the interrupted sweep at 70% speed. In one run the first sweep stopped at 57.66 N and the repeat at 0.175 m/s stopped at 42.21 N, so no brick in wall B moved far enough. Wall A fell completely.

The [Franka Emika Panda visual and collision meshes](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/franka_emika_panda) come from Google DeepMind’s MuJoCo Menagerie under Apache-2.0. The visual meshes and collision surfaces still differ. With the arm at home in Isaac Sim 6.2, we compared the first intersection with the rendered USD triangles against the nearest PhysX ray hit on the same body. The table gives absolute differences in millimetres. These samples measure surface separation along the rays and exclude the contact offset.

| Surface | Rays | Primitive mean | Mesh mean | Primitive maximum | Mesh maximum |
| --- | ---: | ---: | ---: | ---: | ---: |
| Arm links | 8 | 15.253 | 4.200 | 43.869 | 25.138 |
| Finger pads | 18 | 0.787 | 0.097 | 1.534 | 0.320 |

In local coordinates (mm), the link rays crossed Menagerie link 2 at (0, −120, 0) along ±X and ±Z and link 6 at its origin along ±X and ±Y. Each finger received nine rays along +X from the gripping side at y = −5.5, 0, 5.5 and z = −1, 4.5, 9.5 in the driver's finger frame. The largest remaining gap occurred on link 2 from +Z, where the hull spans a recess. These samples do not bound other locations. The hollow cup retains a solid collision proxy.

The glass uses a fixed fracture pattern with uncalibrated separation speeds. The FEM envelope is a shape proxy and can vary with orientation.

These observations cover one run. Contact timing and outcomes can vary. Joint inertias, finger drives, belt rolling resistance and FEM material properties are uncalibrated. The rigid-body results exclude optional deformation and fracture.

## Offline tests

```sh
python3 -S -m unittest tools.drivers.test_isaac_universal_driver
```

These tests use the standard library, the shared scene compiler and an in-memory backend. Run without `-S` with NumPy and Pillow installed to include the OBJ parser and shared depth codec checks. No test starts Kit or requires a GPU.
