# MuJoCo perturbations and camera geometry

MuJoCo simulation only; never tested on or run on physical hardware. All values below are uncalibrated simulation parameters. They are assumptions for repeatable experiments without system identification on hardware.

## Running a profile

All nine MuJoCo drivers accept `--perturb nominal|mild|harsh` and `--seed <int>`, and the mobile room drivers (`g1_mobile_mujoco_driver.py` and `isaac_room_driver.py`) also support `--perturb sim2real`. The defaults are `nominal` and `0`.

```sh
python3 tools/drivers/mujoco_driver.py --scene universal:u5_1_wall_demolition \
  --perturb mild --seed 7 --physics-log wall.jsonl
```

| Parameter | nominal | mild | harsh | sim2real |
|---|---:|---:|---:|---:|
| Tracking delay at 2 ms per step | 0 | 10 ms (5 steps) | 20 ms (10 steps) | 20 ms (10 steps) |
| Public state lag in simulation frames | 0 | 1 | 2 | 2 |
| Free body mass and inertia multiplier | 1 | 0.90–1.10 | 0.80–1.20 | 0.80–1.20 |
| Mobile arm link mass and inertia multiplier (`arm_mass/{seed}`) | 1 | 0.95–1.05 | 0.90–1.10 | 0.90–1.10 |
| Free object sliding friction multiplier | 1 | 0.80–1.15 | 0.65–1.25 | 0.65–1.25 |
| Joint damping multiplier | 1 | 0.90–1.10 | 0.85–1.15 | 0.85–1.15 |
| Initial XY displacement per axis | 0 | ±2 mm | ±4 mm | ±4 mm |
| Object position noise σ per axis | 0 | 0 | 1 mm | 1 mm |
| Hinge angle noise σ | 0 | 0 | 1.5 mrad | 1.5 mrad |
| Brick weld break threshold | disabled | 18 N | 22 N | 22 N |
| Mobile base initial odometry offset (`odom/{seed}`) | 0 | 0 | 0 | ±25 mm, ±0.03 rad |
| Mobile base cumulative travel/turn drift (`odom/{seed}`) | 0 | 0 | 0 | 1.5–2.5% |
| Per-camera hand-eye extrinsic bias (`handeye/{seed}`) | 0 | 0 | 0 | ±10 mm, ±1° |
| Transparent and specular surface depth holes | disabled | glass 85% | glass 100% | `transparent` / `specular` 100% |

The nominal profile adds no perturbation metadata, welds or log fields. The other profiles add `capabilities.perturb` to the greeting, for example `{"profile":"mild","seed":7}`. Step 1 of the private physics log includes `"perturb":"mild","seed":7`. For all nine non-room drivers (including the standing G1 driver), `nominal`, `mild` and `harsh` keep their original RNG streams and outputs unchanged. On the two mobile room drivers (`g1_mobile_mujoco_driver.py` and `isaac_room_driver.py`), `mild`, `harsh` and `sim2real` draw per-arm-link mass and inertia multipliers from a separate RNG stream (`arm_mass/{seed}`, uncalibrated simulation assumptions) without shifting any existing physics, sensor, odometry or hand-eye RNG stream. The physical engine uses the perturbed arm link masses while gravity feedforward uses the unperturbed nominal model, producing real gravity compensation residuals and steady-state tracking errors.

The driver draws uniform multipliers once per run, separately per object and per damping coefficient. Zero damping stays zero. The entire free-object layout shares an XY translation to preserve gaps and stack supports. The sampler bounds the shift for centres inside the declared workspace, rejects penetration and keep-out overlap, and retains the original layout if eight draws fail. Objects deliberately staged outside the workspace can stay outside it.

Two local random streams separate physical parameters from Gaussian measurement errors. State samples follow simulation steps, so polling twice in one step gives the same sample. During startup the oldest available frame fills the delay. The timestamp belongs to the reported frame. Both views of a bimanual joint share its noise sample. TCP, velocities, grip readings and fixtures have the frame lag only. RGB, depth and camera geometry use the current scene.

For bitwise replay, use the same software environment, driver, scene, profile and seed, with identical commands on identical simulation steps. Wall-clock request scheduling can change the step at which a command arrives.

## Control and fracture

Only tracking targets enter the FIFO. Each entry selects a time on the planned trajectory. The servo computes feedback against current simulation data. Safety boxes, joint limits, torque and collision reflexes, stop confirmation and the private physics log use simulator truth. The deadman keeps its monotonic clock. Braking clears pending targets and bypasses the queue. A successful cancel still requires the driver's synchronous hold and stillness check. All existing safety thresholds apply.

`BreakableWeld` adds MJCF equality welds between face-touching boxes named `brick_*` or `wall_*`. Separate columns with a gap stay independent. After each integration step, before another forward solve, the driver selects equality rows by constraint type and ID. It computes the Euclidean norm of the three translational `efc_force` components in newtons, excluding rotational terms. A load strictly above the threshold sets `data.eq_active[id] = 0` for the rest of the run. The private step record includes a `fractured` array with each pair of body names and its `force_n`. No scoring rules change.

The thresholds put the weight of a few stacked 45 g bricks well below the release load and let a short lateral impulse separate them. The higher value in harsh requires more force. This binary constraint approximates adhesion and omits material deformation, fatigue and crack propagation.

## Camera geometry

All nine MuJoCo drivers advertise `["state", "image", "depth"]` in
`hello.capabilities.observations`. Every camera accepts `image`, `depth` and the
direct `camera_info` query. Existing camera names remain available.

| Drivers | Hand-mounted cameras |
|---|---|
| Gantry, Franka, Flexiv, Kinova, xArm 7, PiPER, ARX L5 | `wrist` |
| G1, ALOHA | `left_wrist`, `right_wrist` |

Each wrist view uses a 66° vertical field of view aimed between the fingertips. Kinova reuses the
bracelet camera with its pose and field of view adjusted for the gripper.
ALOHA also retains `wrist_cam_left` and `wrist_cam_right`. The wrist views add no
mass, collision geometry or constraints. The driver synchronizes the pose with
`mj_forward` before reading the current camera extrinsics or taking a snapshot.

```json
{"id":1,"op":"observe","what":"camera_info","args":{"camera":"desk"}}
```

The response's `data` contains `camera`, `width` (640), `height` (480), `intrinsics` with `fx, fy, cx, cy` in pixels, and `extrinsics` with `pos` in world metres and a 3×3 `rot_world_from_cam` matrix. An unknown camera returns an error.

The pinhole model uses square pixels, `fx = fy = height / (2 tan(fovy / 2))` with MuJoCo's vertical field of view converted to radians, and `(cx, cy) = (width / 2, height / 2)`. Pixel coordinates start at the upper left image edge, with pixel centres at half-integers. Image u grows right and v grows down.

The columns of `R = rot_world_from_cam` are MuJoCo's local axes in world coordinates, from `data.cam_xmat`. Local +X points right, +Y up and −Z forward. For world point P and camera position C from `data.cam_xpos`, project as follows.

```text
(x, y, z) = transpose(R) (P - C)
depth = -z                    # visible points require depth > 0
u = cx + fx x / depth
v = cy - fy y / depth
```

OpenCV uses +X right, +Y down and +Z forward. Its camera-to-world rotation is `R diag(1, -1, -1)`. Each RGB, depth or geometry request takes a separate snapshot. Hold the scene still when pairing them.

## RGB-D observations

```json
{"id":2,"op":"observe","what":"depth","args":{"camera":"wrist"}}
```

The reply contains the following `data` object.

```json
{"data":{"camera":"wrist","width":640,"height":480,"encoding":"png16","scale_m":0.001,"depth_png_base64":"<base64>"}}
```

Base64 decoding gives a single-channel unsigned 16-bit PNG. Zero means no
reading (background, out of range or a sensor hole). For each valid pixel,
`z = value * scale_m` is the positive distance in metres along the optical axis.
An off-axis ray travels farther than z. The depth and RGB grids share the
same intrinsics and pixel centres. To recover a world point, use

```text
X_c = (u - cx) * z / fx
Y_c = -(v - cy) * z / fy
Z_c = -z
P = pos + rot_world_from_cam @ [X_c, Y_c, Z_c]
```

`tools/drivers/depth.py` provides the shared `encode_png16`, `decode_png16`,
`degrade` and `payload` functions. The nominal profile preserves rendered z up
to rounding to the nearest millimetre. Non-finite values, values at or below
zero and values above 65.535 m map to zero. The driver treats the last 0.1% of the
MuJoCo far clip distance as background to allow for readback rounding.
These parameters are simulation assumptions without hardware system
identification or physical testing.

| Depth effect | nominal | mild | harsh | sim2real |
|---|---:|---:|---:|---:|
| Zero-mean Gaussian noise σ in metres, z in metres | 0 | 0.002 z² | 0.005 z² | 0.005 z² |
| Missing pixels on each side of a depth jump | 0 | 1 | 2 | 2 |
| Probability of infrared failure on glass / marked surfaces | 0 | 85% (glass) | 100% (glass) | 100% (`transparent` / `specular`) |

A jump is an absolute difference over 20 mm between horizontal or vertical
neighbours in the clean map. The band extends along that row or column.
In `mild` and `harsh`, MuJoCo uses segmentation of the same snapshot to mask
visible geoms belonging to objects marked `fragile` or coloured `glass`,
including their visual rims and bases. In `sim2real`, both mobile room drivers
read the generic `depth` scene attribute (`"transparent"` or `"specular"`) on
objects and fixtures and zero out every visible pixel on those surfaces via
segmentation, without hardcoding object or handle IDs. The noise and dropout
use a local generator seeded by `(seed, simulation step)`. Repeated reads of
the same frame are deterministic and leave state sampling, controls and the
private physics log unchanged.

## Mobile sensor degradation (`sim2real`)

The `sim2real` profile combines the `harsh` physical perturbation parameters
with three additional sensor degradations for the mobile room drivers
(`g1_mobile_mujoco_driver.py` and `isaac_room_driver.py`). All parameters are
uncalibrated simulation assumptions for repeatable stress testing, not values
identified from physical hardware.

1. **Unified odometry drift (`odom/{seed}`)**: An independent RNG stream draws
   a deterministic initial base offset (±0.025 m per horizontal axis, ±0.03 rad
   yaw) and deterministic travel/turn drift scales (1.5–2.5%) that accumulate
   with real chassis motion to maintain one estimated chassis pose `T_est`.
   Every reported or commanded robot-frame world quantity uses the same rigid
   transform `C = T_est · T_true⁻¹`: `state.base` (and `drive` result) reports
   `T_est`; `camera_info` extrinsics derive from `T_est`; `left.tcp`,
   `right.tcp` and `state.objects` map through `C`; and `move_ee` world targets
   are converted back to the body frame through `T_est` (`C⁻¹`) before
   executing on true physics. Static map priors (`stations`, `furniture`,
   `zones`, `fixtures`) remain map truth. Because the deterministic `scripted`
   oracle does not use camera feedback to compensate for odometry drift against
   unshifted map priors, it is not expected to pass `sim2real` trials that rely
   on precise fixture handle poses (such as `r4_occluded_and_drawer_access`).
   Closed-loop `drive` execution and its
   `0.02 m` / `0.02 rad` stop tolerance, `hold`, `deadman`, safety reflexes and
   the private `physics_log` always use physical truth.
2. **Hand-eye extrinsic bias (`handeye/{seed}`)**: An independent RNG stream
   draws a fixed per-camera bias (±10 mm per axis, ±1° per axis) for `head`,
   `left_wrist` and `right_wrist`. The bias is applied only to reported
   `camera_info` extrinsics; RGB and depth rendering always use the true
   physical camera pose.
3. **Attribute-driven depth holes**: Both drivers read `depth: "transparent" |
   "specular"` from the scene definition and zero out matching segmented
   surfaces in PNG16 depth output (which downstream `probe_depth` reports as
   `depth_hole`).

## Verification

With MuJoCo and cached assets available locally, run the replay, fracture, projection and reflex tests from the repository root.

```sh
OMP_NUM_THREADS=4 MUJOCO_GL=osmesa EFFERENT_PERTURB_LIVE=1 \
  python3 -m unittest tools.drivers.test_perturb tools.drivers.test_depth
```
