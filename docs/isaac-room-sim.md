# Room Tidy in Isaac Sim 6.2

**Isaac Sim simulation only, never tested on or run on physical hardware.**

The [room driver](../tools/drivers/isaac_room_driver.py) builds the mobile G1
as a 23-DOF floating-base PhysX Articulation (`kinematic_base: false`) with
real torque-limited drive wheels, passive low-friction casters, a prismatic
torso lift (`0.0–0.70 m`), force-limited dual 7-DOF arms, and torque-driven
2-DOF head pan/tilt joints (`head_yaw`, `head_pitch`). Every robot link
experiences real `9.81 m/s²` gravity in PhysX. It loads the same
six seeded [layouts](room-tidy-sim.md) with multi-part furniture
(`room_scenes.FURNITURE`/`DRAWER`), floor-level walkway items (`z = 0`), PBR
interior materials and open-source 3D item meshes, and speaks the same stdio
JSONL v1 protocol as the mobile G1 driver. The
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

The G1 asset fetcher checks the pinned SHA-256 for every file in the G1 cache.
Set `EFFERENT_G1_ASSETS` to override the G1 cache directory. A missing,
unreadable or mismatched file switches the robot to a primitive surrogate.

The interior PBR textures, indoor HDRI, and 3D everyday item meshes are managed
by [isaac_room_assets.py](../tools/drivers/isaac_room_assets.py) and cached out
of repository under `~/.local/share/efferent-isaac/room-assets` (override with
`EFFERENT_ISAAC_ROOM_ASSETS`). Every entry in `MANIFEST` (23 files) pins its
source URL, license (`CC0-1.0` Public Domain, unbranded, no login required),
and SHA-256 digest:

- Indoor lighting HDRI and PBR texture sets (`lythwood_room`, `wood_floor`,
  `oak_veneer_01`, `beige_wall_001`) plus book, notebook, notepad and mug
  meshes from Poly Haven (`CC0-1.0`).
- Unbranded water bottle mesh (`WaterBottle`) from Khronos glTF-Sample-Assets
  (`CC0-1.0`).
- Unbranded can, wrapper and key meshes (`soda-can`, `candy-bar-wrapper`,
  `key`) originally from `kenney.nl` (`CC0-1.0`), fetched via the pinned
  third-party mirror `shorepine/kenney` (commit
  `3694c6879e487c108f55677be7dd2ca75b07cc3b`). Inspecting their GLB JSON chunks
  shows self-contained binary mesh geometry buffers paired with a glTF material
  reference to an external `Textures/colormap.png`; the loader intentionally
  reads only the embedded mesh geometry without fetching `colormap.png` and
  shades each item with a solid PBR material tinted to its canonical task color.

Assets are downloaded only during `--warmup` (or when invoking
`isaac_room_assets.py` directly); no network access occurs at runtime. If any
cached visual asset is missing or fails SHA-256 verification, that surface or
item falls back cleanly to multi-part primitive geometry. The driver reports
both `collision_geometry` (`menagerie_mesh` or `primitive_fallback`) and
`visual_assets` (`pbr_mesh_cache` or `primitive_fallback`) on stderr, in the
greeting, and in the private physics log header.

Warm up once after changing the GPU, Kit cache or asset settings.
`--warmup` fetches and verifies the visual asset cache, builds the furnished
R6 scene, renders all three RGB and depth products and exits before starting
the protocol or watchdog. Keep `ISAAC_KIT_ROOT` consistent across launches if
using a portable Kit cache. After warmup, three fresh processes in
`menagerie_mesh` + `pbr_mesh_cache` mode took 12.32 s, 11.33 s and 12.59 s from
launch to the first complete hello line for `default` with nominal physics. The
host startup deadline remains 15 s.

For evaluation, pass this command template to `efferent-eval` with the
[Room Tidy options](room-tidy-bench.md#running-a-trial).

```sh
--driver-cmd 'python tools/drivers/isaac_room_driver.py --scene {scene} --seed 0 --physics-log {physics_log}'
```

For an individual session use `default` (R1) or `room:<task_id>`.
The seed defaults to zero. The optional `--visual-dr` flag varies the
lighting, wood tint and roughness using the seed. The optional
`--shatter-glass` flag (off by default) enables the glass shatter visual proxy
on scenes containing fragile objects. Compare runs at the same
seed and simulation steps. Changing the seed also changes the layout.
`--perturb nominal` is the default. The `mild` and `harsh` profiles use
the shared layout shifts, mass and friction variations, command and state
delays, and depth degradation. The `sim2real` profile adds three uncalibrated
sensor-degradation assumptions (not identified from physical hardware) on top
of `harsh`: unified odometry drift (`C = T_est · T_true⁻¹` across `state.base`,
`camera_info`, TCPs, `state.objects` and `move_ee` while keeping static map
priors, `drive` control, `hold`, `deadman` and `physics_log` on physical
truth), per-camera hand-eye extrinsic bias on reported `camera_info` only
(RTX rendering cameras stay at true physical poses), and RTX segmentation
depth holes on surfaces marked `depth: "transparent" | "specular"` in
[room_scenes.py](../tools/drivers/room_scenes.py) (see
[perturb-sim.md](perturb-sim.md)). Arm servo dynamics differ across simulators.

## Motion and contact

The driver reuses the mobile G1 MJCF for forward and inverse kinematics,
path checks and joint limits, while simulating the full robot in PhysX as a
single floating-base articulation (`/G1/chassis`) under the CPU PGS solver
with stabilization at 240 Hz:

- **Wheeled base (`kinematic_base: false`)**: the floating chassis rests on
  two revolute drive wheels (`axle_left_wheel`, `axle_right_wheel`, 10 N·m
  torque cap, velocity-controlled with `WHEEL_DAMPING = 40 N·m·s/rad` during
  `drive`, and latched once `max(|wheel_omega|) < 0.05 rad/s` with the shared
  `500 N·m/rad` parking-brake stiffness and `150 N·m·s/rad` PhysX brake
  damping when stationary) mounted on a passive spring-damper
  rigid-axle droop bogie (`wheel_susp`, travel `[-8, 0]` mm, `20000 N/m`,
  `600 N·s/m`, `-11 mm` preload target shared with MuJoCo in
  [room_scenes.py](../tools/drivers/room_scenes.py)), plus two passive
  low-friction spherical casters (`friction = 0.003` with `min` combine
  mode). Both drive-wheel colliders (`left_wheel`, `right_wheel`, friction
  `1.2`, restitution `0.0`, `contactOffset = 0.001 m`) share the same PhysX
  compliant-material helper (`_paint_compliant_material`) as the finger pads
  with `WHEEL_TIRE_CONTACT_STIFFNESS = 200_000.0 N/m` and
  `WHEEL_TIRE_CONTACT_DAMPING = 1_600.0 N·s/m` per contact point
  (`compliantContactAccelerationSpring = False`, uncalibrated assumption).
  Because PhysX applies compliant spring-damper terms per contact point,
  effective single-wheel radial stiffness scales with active contact count
  (`n ≈ 2.0` on hard floor → `400.2 kN/m`, `0.292 mm` static penetration
  under `116.9 N`; `n ≈ 2.9–3.0` on flat carpet → `596.5 kN/m`, `0.198 mm`
  static penetration under `117.8 N`). Chassis tilt exceeding 5° latches a
  fatal stop.
- **Carpet zone and beveled threshold**: the driver reads the exact same
  `CARPET` / `FLOOR_ZONES` definition from
  [room_scenes.py](../tools/drivers/room_scenes.py) (`x ∈ [-0.30, 0.44]` m,
  `y ∈ [-0.32, 0.58]` m, `4 mm` threshold height `<= 10 mm`, `40 mm` beveled
  ramp edges, flat top `x ∈ [-0.26, 0.40]` m, `y ∈ [-0.28, 0.54]` m;
  uncalibrated simulation assumptions, excluded from `OBSTACLES` /
  `state.furniture`) to author the five PhysX carpet collision boxes with a
  matte procedural fabric shader (no external unhashed assets) and PhysX
  static/dynamic friction (`0.95`, restitution `0.0`). Wheel and caster
  contacts with traversable carpet geoms are whitelisted alongside the hard
  floor, while arm, hand or body contacts with the carpet still trigger
  `static_collision`.
- **Torso lift**: a prismatic `lift` joint moves the vertical carriage across
  `height_m` in `[0.0, 0.70]` m at up to 0.05 m/s (`600 N` max force,
  `resumable: true`), reaching floor items at `z = 0`.
- **Real upper-body gravity and nominal-model feedforward**: every robot link
  (chassis, wheels, pelvis, waist, torso, arms, hands and head) runs with
  `disable_gravity=False` under real `9.81 m/s²` PhysX gravity, with upper-body
  link masses, centers of mass and principal inertias copied from the active
  G1 model and chassis ballast matching MuJoCo's deck + internal leg mass.
  Every step, the controller computes gravity torques `g_nom(q)` from an
  unperturbed nominal robot model and applies them as PD position target
  offsets (`tau_ff / K`) on the lift, arm and head drives. Under `nominal`,
  physical link masses match the nominal model; under `mild`, `harsh` and
  `sim2real`, the independent `arm_mass/{seed}` RNG stream perturbs physical
  arm link masses and inertias (`±5%` in `mild`, `±10%` in `harsh` and
  `sim2real`; uncalibrated simulation assumptions) while feedforward stays on
  the nominal model, producing real gravity residuals and steady-state tracking
  errors.
- **Torque-driven head joints (`head_yaw`, `head_pitch`)**: the head camera
  assembly (`head_yaw_link` 0.15 kg, `camera_mount` 0.35 kg with forward-offset
  COM) is built as two serial PhysX revolute joints with force-limited angular
  PD drives sharing parameters with the MuJoCo room driver (`20 N·m/rad`,
  `1.0 N·m·s/rad`, `±2.0 N·m`, `1.5 rad/s` velocity cap, limits
  `[-1.05, 1.05]` rad yaw and `[-0.85, 0.40]` rad pitch). Joint positions and
  velocities are read back from PhysX every step (no kinematic overwrite);
  `look_head` follows a smooth minimum-jerk trajectory and confirms rest via
  `hold()`, aborting with a recoverable stop (`look_head outside tolerance`) if
  either joint finishes more than `HEAD_TOL_RAD = 0.01 rad` from target.
- **Force-limited dual arms**: all 14 arm revolute joints use PhysX PD drives
  capped directly from the Menagerie G1 actuator force ranges shared with the
  MuJoCo driver (`model.actuator_forcerange` indexed by `all_arm_act`,
  `[25, 25, 25, 25, 25, 5, 5]` N·m per arm) with rotor armature inertia and
  velocity limits. Projected joint torques and tracking errors are sampled
  every step and logged in the private physics stream. Sustaining `>= 98%` of a
  joint torque cap for 4 consecutive steps triggers a recoverable torque
  reflex; exceeding `0.12 rad` tracking lag during `move_ee` or `move_j`
  triggers a recoverable blocked-joint reflex.
- **Grippers and contacts**: the four prismatic fingers (`40 N` cap), under-desk
  recessed desk drawer (built directly from the shared `room_scenes.FURNITURE`
  housing, `DRAWER` box/pull/neck geometry, MJCF drawer mass, and MJCF
  `desk_drawer` prismatic slide limits `[0, DRAWER_MAX_Q]` = `[0, 0.112]` m)
  and free objects simulate in the same PhysX scene. Grasp
  feedback requires opposing finger forces on the same body. Objects can slip
  during transit. PhysX contact impulses projected onto the contact normal and
  divided by the step duration supply the forces in the log. The four mobile
  finger-pad colliders (`i in r.finger_geoms`, friction `1.6`, restitution
  `0.0`) bind a PhysX compliant contact material (`PhysxSchema.PhysxMaterialAPI`)
  targeting the shared single-pad total stiffness
  `FINGER_PAD_STIFFNESS_NM = 4000.0 N/m` and total damping
  `FINGER_PAD_DAMPING_NSM = 40.0 N·s/m` in
  [room_scenes.py](../tools/drivers/room_scenes.py). Because PhysX applies
  compliant spring-damper terms per contact point, the per-contact attributes
  are split by `FINGER_PAD_BOX_CONTACTS = 4`
  (`compliantContactStiffness = K_pad / 4 = 1000.0 N/m`,
  `compliantContactDamping = B_pad / 4 = 10.0 N·s/m`,
  `compliantContactAccelerationSpring = False` so units stay strictly N/m and
  N·s/m, unscaled by body mass). Splitting by 4 is a geometry-dependent
  approximation calibrated on the four-corner box-pad vs box-object (`book_1`)
  contact patch; curved or edge contacts with fewer contact points yield
  proportionally lower total pad stiffness. Non-finger robot colliders,
  objects, furniture and non-room drivers remain unchanged. All finger-pad
  contact parameters are uncalibrated simulation assumptions rather than
  hardware measurements.
- **Force control (`capabilities.force_control: true`)**: shares the room
  driver limits, `GUARDED_EE_SPEED = 0.015 m/s` guarded move speed cap,
  and fail-closed validation (no clamping). `move_ee` accepts optional
  `stop_on_contact_n` in `(0, 30]` N using live PhysX normal contact forces
  between `(active arm palm/fingers + currently held object/handle)` and
  external colliders outside the robot and held object (excluding internal
  pinch forces), stopping via the unchanged 5-step frozen-displacement
  `hold()`. Every `move_ee` returns
  `result: {"stopped_on_contact": <bool>, "contact_n": <peak external N>}`
  (guarded moves do not exempt hand contact with static furniture; collision,
  torque-reflex and unconfirmed-hold protections remain unchanged). `grip`
  accepts optional `width_m` in `[0, 0.08]` m (real
  prismatic finger targets) and `max_force_n` in `(0, 40]` N via servo
  setpoint clamping (`ctrl >= q - (0.5 * max_force_n) / FINGER_STIFFNESS`
  during motion and hold, without mutating PhysX `maxForce` limits),
  leaving subsequent default `grip` commands unaffected.

Measured force-limited arm behavior on the full room driver (`r6_full_room_open_tidy`,
`seed 0`, nominal):

- **Payload sag and tracking error**: holding `book_1` (`0.06 kg`, `3.3 N`
  opposing finger force) increases steady-state right-arm max joint tracking
  error from `0.0014 mrad` (unloaded) to `0.0354 mrad` (`-0.025 N·m` shoulder
  pitch torque). Adding a `0.50 kg` (`-4.905 N`) downward load on the held book
  produces `2.02–2.07 mm` TCP sag, `3.350 mrad` max joint tracking error, and
  `[-1.696, -0.284, -1.002, -0.672, 0.085, -0.534, 0.001]` N·m joint torques.
- **Force-limited desk collision stop**: commanding the right TCP downward
  through the desk surface (`z = 0.74 m`) toward `cmd_z = 0.7208 m` arrests the
  actual TCP at `tcp_z = 0.7503 m` (`82.5 N` desk contact normal force, peak
  `91.7 N`), saturating `right_wrist_pitch_joint` at its `5 N·m` cap for four
  consecutive steps (`5.47`, `5.45`, `5.19`, `5.08 N·m`, with shoulder pitch at
  `24.17 N·m` and `0.107 rad` tracking lag) and tripping
  `torque reflex: right joint 6 hit 5 N m limit`, followed by a confirmed
  post-stop hold (`max_qd = 0.00093 rad/s`).

The [station and frame conventions](room-tidy-sim.md#frames-and-reach)
apply. Give `move_ee` world coordinates. Both TCPs and all camera poses
are in the world frame. The planner checks each arm's safety box in the
base frame shifted vertically by the torso lift offset (`height_m - 0.70`).
A `drive` turns first, then translates, and must settle within `0.02 m` and
`0.02 rad` of its goal. Limits per command are ±π/2 rad and ±0.5 m, with rates
capped at 0.3 rad/s and 0.1 m/s. `state` exposes `torso` and `furniture`
footprints. `look_head` takes absolute mount-relative yaw in [−1, 1] rad and
pitch in [−0.8, 0.35] rad. Only one goal can run at a time.

Contact with furniture or an unheld item during travel or torso lift causes a
recoverable stop. The first nonzero drive or arm carry in R5 injects
one recoverable stop. Recovery requires host approval. After a goal,
cancel or stop, the driver brakes the wheels, holds the torso lift and head,
decelerates the arms and requires five consecutive strictly frozen quiet steps
(targets and `ctrl` unchanged across the window). Stillness is checked from
measured per-step displacement and the full 5-step window span across all
robot joints, chassis pose and both TCPs against the unchanged `1e-3` limits
(1e-3 rad/s for rotary joints and chassis rotation, 1 mm/s for sliders,
chassis translation and TCPs — ten times the mobile MuJoCo driver's
tolerances), backed by a `1e-2` coarse solver-velocity guard to reject
high-frequency jitter or divergence. A failed hold, chassis tilt
exceeding 5°, or 500 ms of host silence latches a fatal stop. The synchronous
post-goal hold refreshes the receive clock on completion. An idle image or
depth read also refreshes it on return. A read during motion cannot extend the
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
perturbation, `mobile_base: true`, `kinematic_base: false`,
`collision_geometry` and `visual_assets`. The logger records poses, held IDs,
drawer travel, per-object motion and peak forces, collisions, high releases,
per-joint arm torques and tracking errors at every step. Keep these logs
private. Vision sessions must redact object truth and gripper identities.

## Optional glass shatter visual proxy

`--shatter-glass` is off by default (`False`). When omitted, no shard or rack
prims are added to the USD stage and the scene, greeting, state and private
physics log are unchanged.

When explicitly enabled on a room scene containing a fragile object, the driver
reuses the shared fragment builder and shatter visual proxy from
[isaac_universal_driver.py](../tools/drivers/isaac_universal_driver.py)
(eight hidden OmniGlass convex-hull shards parked outside the room walls with
`FilteredPairsAPI` excluding the robot and all non-shard rigid bodies, and
omitted from `geom_ids` so shards never trigger robot collision reflexes or
`static_collision`). Triggering uses the shared `RoomGlassRule` thresholds in
[room_scenes.py](../tools/drivers/room_scenes.py) aligned with `fragile_intact`
in [rules.rs](../src/eval/room_tidy/rules.rs) (`other_n > 6 N`,
`tilt_deg >= 15°`, `pos[2] < 0.68 m`, or high release `> 50 mm` above support),
evaluated strictly after each step's physical truth is written to
`--physics-log` so `judge` scoring is unaffected. On the first violation, the
intact cup's visual mesh (`/cup_<id>`) is hidden while its rigid body continues
simulating and logging physical truth normally, the eight shards (each
`original_mass / SHARD_COUNT`) are released at the cup's pose and velocity,
`state.objects` marks the item with `shattered: true`, and RTX depth holes
continue to cover `/shard_` paths. This is a visual proxy only (not
finite-element fracture mechanics, soft bodies, cloth or fluids).

## Known limits

- All robot links (chassis, wheels, torso, arms, hands and head) simulate
  under real `9.81 m/s²` PhysX gravity with static nominal-model gravity
  feedforward (`g_nom(q) / K`) and no integral trim or payload estimation.
  Head link inertias, head PD gains and non-nominal arm link mass mismatch
  ranges (`±5%` in `mild`, `±10%` in `harsh` and `sim2real`) are uncalibrated
  simulation assumptions rather than hardware system identification. Payloads
  and mass mismatches produce real arm sag and joint torque loads.
- The primitive fallback approximates the standing body and its clearance when
  the G1 mesh cache is absent, and substitutes simple primitive shapes when
  visual assets are absent. The OmniGlass cup has a hollow visual shell and a
  solid collider. Round items use inscribed 32-sided convex hulls to stabilize
  opposing finger contacts. Baseboards and other trim details have no collision
  shapes.
- Mesh colliders use cooked convex hulls and the source model's primitive
  proxies. At the home pose, rays from 180 mm off the visual mesh origin
  along local link axes compared the first visual triangle hit with the
  first PhysX hit on the same link. Absolute differences were 0.43–0.79 mm
  for three left wrist yaw hits and 0.40–1.68 mm for four left elbow hits.
  A ray along local +X through the left hip roll link hit the hull
  51.29 mm before the visual surface. These samples do not bound the
  whole robot. A ray starting inside a hull has no comparable entry hit.
- In closed finger–object–tabletop contact loops under CPU PGS with
  stabilization enabled, PhysX can report steady-state solver velocities
  (`~1.1–1.3e-3` m/s on fingers and arm joints, `~0.19` rad/s on the held
  object) that exceed actual integrated step displacement (`<= 2e-5` m/s on
  fingers, `<= 8e-5` rad/s on arms, `~2e-4` rad/s on the held object) by
  one to three orders of magnitude. To prevent false `hold not confirmed`
  lockouts without relaxing `HOLD_STILL_TOL` (`1e-3`), `RoomBackend.hold()`
  confirms rest from per-step and 5-step-window measured displacements across
  joints, chassis pose and TCPs while keeping a `1e-2` coarse solver-velocity
  guard (`HOLD_SOLVER_VEL_MAX`) against jitter or divergence. The MuJoCo
  drivers are unaffected.
- With PhysX compliant finger pads enabled (uncalibrated simulation
  assumptions targeting single-pad `K_pad = 4000 N/m`, `B_pad = 40 N·s/m`,
  split across 4 box-corner contacts as `1000 N/m` and `10 N·s/m` per contact
  point with `compliantContactAccelerationSpring = False`), the first-step
  normal impulse on initial finger-to-object contact during a guarded
  `move_ee` (`stop_on_contact_n` at `GUARDED_EE_SPEED = 0.015 m/s`) drops
  substantially on `book_1` (from ~4.77 N rigid to ~1.12 N at a 1 N threshold
  and ~3.03 N at a 3 N threshold, cleanly separating thresholds).
  Residual first-step impact remains governed by pad compliance and the 240 Hz
  step size, and contact between a rigid held object (such as `glass_cup`) and
  a rigid furniture surface remains rigid-on-rigid at the bottom interface.
- Default `grip(action="close")` steady-state single-pad pinch force differs
  between simulators (~10–11 N per pad in MuJoCo vs ~3.2 N per pad in Isaac
  under `FINGER_PINCH_MARGIN = 0.013 m` and `FINGER_STIFFNESS = 250 N/m`);
  harmonizing default pinch force is left to a separate follow-up.
- **Wheel–floor contact compliance difference (PhysX vs MuJoCo)**:
  drive-wheel radial contact stiffness differs between the two room engines
  (uncalibrated assumptions). The MuJoCo room driver keeps its default
  `solref=(0.004, 1)` solver contact stiffness, giving approximately
  `5.85–12.56 MN/m` per wheel and `10–20 µm` static penetration
  (near-rigid: `0.0204 mm` / `5.85 MN/m` on hard floor with `n = 2`,
  `0.0095 mm` / `12.56 MN/m` on flat carpet with `n = 4–5`). The Isaac room
  driver uses a compliant drive-wheel tire material
  (`WHEEL_TIRE_CONTACT_STIFFNESS = 200_000.0 N/m`,
  `WHEEL_TIRE_CONTACT_DAMPING = 1_600.0 N·s/m` per contact point,
  `compliantContactAccelerationSpring = False`, friction `1.2`), giving
  approximately `0.40–0.60 MN/m` per wheel and `0.20–0.29 mm` static
  penetration (`0.292 mm` / `400.2 kN/m` on hard floor with `n = 2.0`,
  `0.198 mm` / `596.5 kN/m` on flat carpet with `n = 2.9–3.0`). This
  asymmetry reflects solver-specific stability boundaries under unchanged
  `hold()` criteria (which also differ between engines: `1e-4` in MuJoCo vs
  `1e-3` in Isaac): in PhysX CPU PGS, rigid or near-rigid (`~5–14 MN/m`)
  multi-point wheel contacts along the `4 mm` carpet bevel intersection
  excite chassis roll micro-chatter (`~1.2–2.0e-3 rad/s > 1e-3`) and cause
  `hold not confirmed` failures when straddling the edge; conversely,
  softening MuJoCo's wheel contacts into the `400–600 kN/m` range under
  either negative or positive `solref` leaves `~1.5–6e-4 rad/s` limit-cycle
  oscillations on `condim=6` carpet contacts and loaded torso lifts,
  preventing MuJoCo from confirming its `1e-4` `hold()` window.
- **Carpet rolling-resistance engine difference (PhysX vs MuJoCo)**:
  both room drivers build the same `4 mm` beveled carpet geometry and bind
  the same sliding friction (`0.95`, uncalibrated simulation assumption) from
  [room_scenes.py](../tools/drivers/room_scenes.py). In MuJoCo, carpet
  colliders enable `condim="6"` with torsional (`1.5 mm`) and rolling
  (`2.0 mm`) friction lengths plus caster–carpet `<contact><pair>` rolling
  friction (`0.015`), generating real contact-level rolling and turning
  resistance (~`8.3×` steady-state drive torque on flat carpet vs hard
  floor). PhysX has no native `condim=6` rolling-friction equivalent for
  rolling wheel contacts; the Isaac room driver intentionally does **not**
  fake rolling resistance in the `drive` controller (no carpet-zone velocity
  derating or artificial drag term), so Isaac models the physical `4 mm`
  beveled threshold geometry and `0.95` static/dynamic carpet friction but
  not MuJoCo-equivalent rolling resistance on the flat carpet interior.
  With compliant drive-wheel tires enabled, Isaac steady-state flat-carpet
  vs hard-floor drive torque ratio drops from ~`1.9×` (rigid) to ~`1.06×`
  (`0.0440 N·m` on flat carpet vs `0.0415 N·m` on hard floor), while
  beveled `4 mm` threshold traversal stays clean across all four edges
  (peak chassis tilt `0.764°` south entry, `1.458°` north exit, `0.764°`
  west entry, `0.831°` west reverse exit; final XY error `<= 0.12 mm`,
  heading error `<= 0.11 mrad`, and `0.05 mm` XY error on a 90° in-place
  carpet turn with zero `static_collision`).
- **Parking-brake damping difference (PhysX vs MuJoCo)**: both room drivers
  share `WHEEL_BRAKE_STIFFNESS_NM_RAD = 500.0 N·m/rad` and the single
  engage rule `max(|wheel_omega|) < 0.05 rad/s` from
  [room_scenes.py](../tools/drivers/room_scenes.py). MuJoCo retains its
  velocity-servo damping `kv = 25.0 N·m·s/rad` during braking, whereas the
  Isaac driver uses `WHEEL_DAMPING = 40.0 N·m·s/rad` during `drive` and
  switches to `WHEEL_BRAKE_DAMPING = 150.0 N·m·s/rad` while braked (still
  capped by `WHEEL_MAX_FORCE = 10.0 N·m`). Leaving brake damping at
  `40.0 N·m·s/rad` still triggers `hold not confirmed` on carpet-edge
  straddle stops (as well as wheel micro-jitter after in-place carpet
  turns); keeping stationary brake damping at `150.0 N·m·s/rad` damps wheel
  velocity cleanly below `1e-3` (`wv = [0.00046, -0.00039] rad/s` after a
  90° in-place carpet turn with compliant tires) without altering `drive`
  dynamics or relaxing `hold()` tolerances.
- Shader compilation and synchronous camera reads can stall the Kit
  main thread. A slow render during motion can trip the watchdog.
- When `--shatter-glass` is enabled, the released glass shards are a visual
  proxy only and do not collide with the robot or other graspable objects;
  meanwhile the visually hidden original cup rigid body remains in the PhysX
  simulation so the robot can still contact it.

Run offline checks without launching Kit.

```sh
python3 -m unittest tools.drivers.test_isaac_room_driver
python3 -S -m unittest tools.drivers.test_isaac_room_driver
```
