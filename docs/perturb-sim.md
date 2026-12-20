# MuJoCo perturbations and camera geometry

MuJoCo simulation only; never tested on or run on physical hardware. All values below are uncalibrated simulation parameters. They are assumptions for repeatable experiments without system identification on hardware.

## Running a profile

All nine MuJoCo drivers accept `--perturb nominal|mild|harsh` and `--seed <int>`. The defaults are `nominal` and `0`.

```sh
python3 tools/drivers/mujoco_driver.py --scene universal:u5_1_wall_demolition \
  --perturb mild --seed 7 --physics-log wall.jsonl
```

| Parameter | nominal | mild | harsh |
|---|---:|---:|---:|
| Tracking delay at 2 ms per step | 0 | 10 ms (5 steps) | 20 ms (10 steps) |
| Public state lag in simulation frames | 0 | 1 | 2 |
| Free body mass and inertia multiplier | 1 | 0.90–1.10 | 0.80–1.20 |
| Free object sliding friction multiplier | 1 | 0.80–1.15 | 0.65–1.25 |
| Joint damping multiplier | 1 | 0.90–1.10 | 0.85–1.15 |
| Initial XY displacement per axis | 0 | ±2 mm | ±4 mm |
| Object position noise σ per axis | 0 | 0 | 1 mm |
| Hinge angle noise σ | 0 | 0 | 1.5 mrad |
| Brick weld break threshold | disabled | 18 N | 22 N |

Nominal leaves the greeting, model XML and log schema unchanged. The other profiles add `capabilities.perturb` to the greeting, for example `{"profile":"mild","seed":7}`. Step 1 of the private physics log includes `"perturb":"mild","seed":7`.

The driver draws uniform multipliers once per run, separately per object and per damping coefficient. Zero damping stays zero. The entire free-object layout shares an XY translation to preserve gaps and stack supports. The sampler bounds the shift for centres inside the declared workspace, rejects penetration and keep-out overlap, and retains the original layout if eight draws fail. Objects deliberately staged outside the workspace can stay outside it.

Two local random streams separate physical parameters from Gaussian measurement errors. State samples follow simulation steps, so polling twice in one step gives the same sample. During startup the oldest available frame fills the delay. The timestamp belongs to the reported frame. Both views of a bimanual joint share its noise sample. TCP, velocities, grip readings and fixtures have the frame lag only. Images and camera geometry use the current scene.

For bitwise replay, use the same software environment, driver, scene, profile and seed, with identical commands on identical simulation steps. Wall-clock request scheduling can change the step at which a command arrives.

## Control and fracture

Only tracking targets enter the FIFO. Each entry selects a time on the planned trajectory. The servo computes feedback against current simulation data. Safety boxes, joint limits, torque and collision reflexes, stop confirmation and the private physics log use simulator truth. The deadman keeps its monotonic clock. Braking clears pending targets and bypasses the queue. A successful cancel still requires the driver's synchronous hold and stillness check. All existing safety thresholds apply.

`BreakableWeld` adds MJCF equality welds between face-touching boxes named `brick_*` or `wall_*`. Separate columns with a gap stay independent. After each integration step, before another forward solve, the driver selects equality rows by constraint type and ID. It computes the Euclidean norm of the three translational `efc_force` components in newtons, excluding rotational terms. A load strictly above the threshold sets `data.eq_active[id] = 0` for the rest of the run. The private step record includes a `fractured` array with each pair of body names and its `force_n`. No scoring rules change.

The thresholds put the weight of a few stacked 45 g bricks well below the release load and let a short lateral impulse separate them. The higher value in harsh requires more force. This binary constraint approximates adhesion and omits material deformation, fatigue and crack propagation.

## Camera geometry

Send an observation request with the same camera name used for `image`.

```json
{"id":1,"op":"observe","what":"camera_info","args":{"camera":"desk"}}
```

The response's `data` contains `camera`, `width` (640), `height` (480), `intrinsics` with `fx, fy, cx, cy` in pixels, and `extrinsics` with `pos` in world metres and a 3×3 `rot_world_from_cam` matrix. An unknown camera returns an error. This direct query preserves the advertised observations list `["state","image"]`.

The pinhole model uses square pixels, `fx = fy = height / (2 tan(fovy / 2))` with MuJoCo's vertical field of view converted to radians, and `(cx, cy) = (width / 2, height / 2)`. Pixel coordinates start at the upper left image edge, with pixel centres at half-integers. Image u grows right and v grows down.

The columns of `R = rot_world_from_cam` are MuJoCo's local axes in world coordinates, from `data.cam_xmat`. Local +X points right, +Y up and −Z forward. For world point P and camera position C from `data.cam_xpos`, project as follows.

```text
(x, y, z) = transpose(R) (P - C)
depth = -z                    # visible points require depth > 0
u = cx + fx x / depth
v = cy - fy y / depth
```

OpenCV uses +X right, +Y down and +Z forward. Its camera-to-world rotation is `R diag(1, -1, -1)`. For moving cameras, image and geometry requests take separate snapshots. Hold the pose fixed when pairing them.

## Verification

With MuJoCo, cached assets and commit `1a91818` available locally, run the replay, fracture, projection and byte comparison tests from the repository root.

```sh
OMP_NUM_THREADS=4 MUJOCO_GL=osmesa EFFERENT_PERTURB_LIVE=1 \
  python3 -m unittest tools.drivers.test_perturb
```
