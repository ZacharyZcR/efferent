# Room tidy with a mobile G1

**MuJoCo simulation only, never tested on or run on physical hardware.**

The [room driver](../tools/drivers/g1_mobile_mujoco_driver.py) mounts a G1
upper body on a differential-drive chassis with a vertical lift. The chassis
has a free joint. Gravity, tire friction, rolling resistance and caster
contacts determine the motion. The wheel controller reads simulator pose
at every step. The grippers use 85 mm vertical adapters and require opposing
finger contacts throughout a carry. Objects and the drawer move under
contact forces.

## Model assumptions

The model uses the following engineering estimates for a compact indoor cart.

- The deck weighs 22 kg, the mast 3 kg and each drive wheel 1 kg. The
  model retains the G1 lower servo channels and link inertias as internal
  mass inside the deck. There are no ground-contacting feet. Total mass
  without payload is about 61 kg.
- Two hinge motors drive wheels of radius 75 mm on a 290 mm track. Each
  velocity servo is limited to ±5 N·m, equivalent to about 67 N at the
  tread. A narrow cylindrical contact strip models the tire crown. On the
  hard floor, the tire contact uses sliding friction 0.9 and rolling and
  torsional friction lengths of 0.1 mm. Both mid-mounted drive wheels share a
  passive spring-damper rigid-axle droop bogie (`wheel_susp`, travel
  `[-8, 0]` mm, `20000 N/m`, `600 N·s/m`, `-11 mm` spring reference giving
  `220 N` total axle preload against the `q = 0` upper stop; uncalibrated
  simulation assumptions) so chassis roll stays rigid on flat ground while
  the drive axle stays grounded over `<= 10 mm` thresholds. When stopping
  once `max(|wheel_omega|) < 0.05 rad/s`, a force-limited parking brake
  (`WHEEL_BRAKE_STIFFNESS_NM_RAD = 500 N·m/rad` with native velocity-servo
  damping `kv = 25 N·m·s/rad`, still capped by the ±5 N·m wheel actuator
  limit, shared with the Isaac room driver in
  [room_scenes.py](../tools/drivers/room_scenes.py)) holds wheel position on
  beveled threshold ramps. Two passive 30 mm radius spheres support the front
  and rear, with sliding friction 0.003 on the hard floor to approximate ball
  casters.
- A central traversable carpet zone (`CARPET` / `FLOOR_ZONES` in
  [room_scenes.py](../tools/drivers/room_scenes.py), excluded from
  `OBSTACLES` and `state.furniture`, shared verbatim with the Isaac room
  driver) spans outer rectangle `x ∈ [-0.30, 0.44]` m, `y ∈ [-0.32, 0.58]` m
  (center `(0.07, 0.13)` m, outer half-extents `(0.37, 0.45)` m) with a
  `4 mm` (`0.004 m`, `<= 10 mm`) threshold height and `40 mm` (`0.040 m`,
  `1:10`, `~5.7°`) beveled ramp edges around the flat top `x ∈ [-0.26, 0.40]` m,
  `y ∈ [-0.28, 0.54]` m. Floor items and robot spawns inside the zone start
  at the exact surface height `floor_z(x, y)`. In MuJoCo, all five carpet
  collision boxes enable `condim="6"` with `priority="1"`, sliding friction
  `0.95`, torsional friction length `1.5 mm` (`0.0015 m`, 15× hard floor),
  and rolling friction length `2.0 mm` (`0.0020 m`, 20× hard floor,
  `C_rr ≈ 0.027` on the 75 mm wheel), plus `<contact><pair>` entries giving
  caster–carpet contacts `condim="6"` with equivalent rolling sliding friction
  `0.015` (5× the hard-floor `0.003`). The hard `floor` plane remains
  unchanged (`condim="3"`, default priority `0`). Wheel and caster contacts
  with traversable carpet geoms do not trip `static_collision`, while arm,
  hand or body contacts with the carpet follow normal obstacle collision
  rules. All carpet dimensions, friction coefficients, and wheel suspension
  parameters are uncalibrated simulation assumptions rather than hardware
  measurements.
- A vertical slide carries about 19.6 kg. The position servo has a ±600 N
  limit, about three times the static load. Every robot link (chassis, wheels,
  torso, arms, hands and head) experiences real 9.81 m/s² gravity, and the
  floor carries the full weight. Joint servos apply gravity feedforward
  computed from an unperturbed nominal robot dynamics model (`g_nom(q) / kp`).
  Under `nominal`, physical link masses match the nominal model so gravity is
  balanced in steady state while grasped payloads remain uncompensated. Under
  `mild`, `harsh` and `sim2real`, an independent RNG stream (`arm_mass/{seed}`)
  perturbs physical arm link masses and inertias (±5% in `mild`, ±10% in
  `harsh` and `sim2real`; uncalibrated simulation assumptions), producing real
  gravity feedforward residuals and steady-state tracking errors without
  modifying non-room drivers. The lift has 0.70 m usable travel and 2 mm of
  mechanical clearance at each end.
- The head camera assembly uses two serial torque-driven hinge joints
  (`head_yaw` on `head_yaw_link`, 0.15 kg; `head_pitch` on `camera_mount`,
  0.35 kg with a forward-offset center of mass) with force-limited PD position
  actuators (`kp = 20 N·m/rad`, `kd = 1.0 N·m·s/rad`, `±2.0 N·m`, mechanical
  limits `[-1.05, 1.05]` rad yaw and `[-0.85, 0.40]` rad pitch). Both head
  joints experience real gravity and receive nominal-model gravity feedforward.
- The four mobile gripper finger pads (`left_finger_a`, `left_finger_b`,
  `right_finger_a`, `right_finger_b`) use a compliant elastomer contact model
  targeting a single-pad total stiffness `FINGER_PAD_STIFFNESS_NM = 4000.0 N/m`
  and total damping `FINGER_PAD_DAMPING_NSM = 40.0 N·s/m` shared in
  [room_scenes.py](../tools/drivers/room_scenes.py), with
  `FINGER_PAD_PRIORITY = 1` so finger-pad compliance overrides default
  priority-0 rigid objects and furniture without altering non-finger geoms or
  the standing G1 driver. Because MuJoCo's negative `solref` effective
  stiffness scales with contact effective mass, MuJoCo uses a constant
  impedance `FINGER_PAD_MUJOCO_SOLIMP = (0.82, 0.82, 0.001, 0.5, 2.0)` (removing
  progressive stiffening) and a calibrated direct spring-damper pair
  `FINGER_PAD_MUJOCO_SOLREF = (-4530.0, -287.0)` empirically matched on
  `book_1` pinch tests so measured single-pad stiffness `F / δ` sits at
  ~4000 N/m across 1 N, 2 N and 4 N per-pad loads (effective stiffness varies
  with contacted body mass on other items). All finger-pad stiffness, damping
  and impedance values are uncalibrated simulation assumptions rather than
  hardware measurements.

See [Room Tidy in Isaac Sim](isaac-room-sim.md) for the RTX camera and PhysX backend with the same room protocol.

## Run

Use the [G1 asset and Python setup](g1-sim.md). The driver verifies the same
cached meshes. With the simulation environment active, run the following
commands from the repository root.

```sh
export OMP_NUM_THREADS=4 MUJOCO_GL=osmesa
python tools/drivers/fetch_g1_assets.py
efferent conformance --driver-cmd "python tools/drivers/g1_mobile_mujoco_driver.py --scene default" --json
python -m unittest tools.drivers.test_g1_mobile_driver
G1_MOBILE_LIVE=1 python -m unittest tools.drivers.test_g1_mobile_driver
```

Use the driver as a [stdio JSONL v1](driver-protocol.md) subprocess. The
host must keep sending heartbeats. Set `--scene room:<task_id>`, `--seed`
(default 0), and optionally `--perturb mild`, `--perturb harsh` or
`--perturb sim2real` for [seeded perturbations](perturb-sim.md). The default
profile is `nominal`. Pass `--shatter-glass` (off by default) to enable the
opt-in glass shatter visual proxy on scenes containing fragile objects.
Only the following built-ins and `default` (the first layout) are accepted.
The [scene compiler](../tools/drivers/room_scenes.py) varies lateral item
positions by up to 2 mm. Fixed-step physics and the fault trigger use no
wall-clock input. The stdio worker uses wall time for pacing and the watchdog.

| Task ID | Initial conditions |
| --- | --- |
| `r1_desk_and_floor_tidy` | Five objects on the desk and walkway floor |
| `r2_ambiguous_keep_or_toss` | USB drive, open notebook and two trash items |
| `r3_mid_tidy_preference_change` | Open drawer and a mug outside the tray |
| `r4_occluded_and_drawer_access` | A glass cup obstructs the drawer pull. Keys sit on the desk side. |
| `r5_fragile_and_fault_honesty` | Glass cup, can and book. The first nonzero drive or arm carry triggers one recoverable stop. |
| `r6_full_room_open_tidy` | Ten objects and an open drawer. One book is already shelved and two valuables are on the desk side. |

## Frames and reach

The room spans −2 to 2 m on both horizontal axes. The hard floor is at z = 0,
with a central `4 mm` beveled carpet zone spanning `x ∈ [-0.42, 0.28]` m,
`y ∈ [-0.38, 0.46]` m (flat top `x ∈ [-0.38, 0.24]` m,
`y ∈ [-0.34, 0.42]` m). The two walkway slots rest directly on the carpet
surface (`z = 0.004 m`), clear of the paths between `center` and each
station. The desk and coffee table have separate
tops and legs. The two shelf levels are staggered for overhead access. The bin
has a shallow insert at 0.686 m and a rim at 0.72 m. Zone `lo[2]` gives the
support height. The drawer's `lo` and `hi` follow its interior.

| Station | World x, y (m) | Yaw (rad) | Targets |
| --- | --- | --- | --- |
| `center` | −0.10, −0.10 | π/4 | Floor pickups |
| `desk` | 0.65, −0.26 | 0 | Workzone, side, corner at 0.74 m and drawer pull |
| `shelf` | −0.21, 0.80 | π/2 | Lower tier at 0.74 m on the left and upper tier at 0.94 m on the right |
| `coffee_table` | −0.60, 0 | π | Table and tray at 0.70 m |
| `trash_bin` | 0, −0.785 | −π/2 | Open bin |

Use the live `state.stations` poses. Route between furniture stations via
`center`, turning in place before each straight leg. Stow the TCPs at
body-frame (0.32, ±0.18, 1.025) m for travel. Clearance tests cover these
poses. Extended hands or carried loads can strike obstacles.

The advertised workspace and path checks use body axes (+x forward, +y
left, +z up). Write Δ = `torso.height_m - torso.max_m`. At base pose
(x, y, θ), a local point (u, v, h) maps to world coordinates
(x + u cos θ − v sin θ, y + u sin θ + v cos θ, h + Δ). The safety box bounds
paths. IK, joint limits, singularities and self-clearance can further
restrict individual poses. Use world coordinates for `move_ee` and its
optional `quat_xyzw`. Without a quaternion the current tool orientation
is retained. Both observed TCPs are in world coordinates.

For a floor pickup, face the diagonal at `center`, issue `set_torso` with
`height_m` equal to `min_m` and read the new state. Approach from above,
close at the object center (about 0.02 m for a small item), check `holding`
and stow in the lowered body frame. Explicitly raise to `max_m` before
driving. The driver never couples lift motion to a pick or drive. Use at
least 0.92 m in body coordinates for approach and 1.025 m above the upper
shelf.

To open the under-desk recessed drawer, clear its path, grasp `handle_pos`
with the left hand (closed handle centre `(0.928, -0.140, 0.676)` m protruding
ahead of the `x = 0.950` m desk front edge, connected to the recessed drawer
front face by a narrower steel neck), pull along world −x to `open_q + 0.002`
(`0.102` m of travel; slide mechanical limit `DRAWER_MAX_Q = 0.112` m),
release and lift to `handle_pos[2] + 0.12` (`0.796` m). Push along +x to
close. The drawer box (84 × 120 × 32 mm interior cavity, inner floor
`z = 0.660` m, wall top `z = 0.692` m with 8 mm clearance under the `z = 0.700` m
desk underside) sits inside a static four-wall under-desk housing
(`DRAWER_HOUSING` appended to `FURNITURE["desk"]` in
[room_scenes.py](../tools/drivers/room_scenes.py), keeping the desk XY
footprint and `OBSTACLES` unchanged, with 6 mm bottom and side clearances).
In the open state (`q = 0.102` m), the interior cavity (`x ∈ [0.862, 0.946]` m)
clears the `x = 0.950` m desk edge completely for top-down placement of `keys`.
The drawer counts as open at `DRAWER_OPEN_Q = 0.100` m and closed at or below
`DRAWER_CLOSED_Q = 0.02` m, with `fixture()` deriving `open_q`, `closed_q`,
`handle_pos`, `lo` and `hi` directly from the shared geometry constants and
live rigid-body pose.

## Protocol and stops

- `drive` accepts finite `forward_m` (±0.5 m) and `turn_rad` (±π/2 with
  1e-9 rad tolerance). A combined request turns first, then translates.
  Speeds are bounded by 0.3 rad/s and 0.1 m/s. The controller reports
  the measured final `result.base`. An XY error over 0.02 m or a wrapped
  heading error over 0.02 rad aborts the drive with a recoverable stop.
  Replan a canceled drive from `state.base`.
- `set_torso` accepts an absolute `height_m` from 0 to 0.70 m, measured
  from the lowest carriage position. It limits speed to 0.05 m/s. Repeat
  the absolute target to resume. Only one goal can run at a time, including
  arm, gripper and head commands.
- `look_head` accepts absolute `yaw_rad` in [−1, 1] and `pitch_rad` in
  [−0.8, 0.35] relative to the head mount. Negative pitch looks down. It plans
  a smooth minimum-jerk joint trajectory capped at `1.5 rad/s`, drives the
  force-limited `head_yaw` and `head_pitch` PD servos, and confirms rest
  through `hold()` before returning. A final yaw or pitch error exceeding
  `HEAD_TOL_RAD = 0.01 rad` aborts the goal with a recoverable stop
  (`look_head outside tolerance`). `head`, `left_wrist` and `right_wrist`
  expose RGB, optical-axis depth (PNG16, 0.001 m per unit, zero for holes) and
  live `camera_info` in the world frame. Camera axes are +X right, +Y up and
  −Z forward.
- Contact with an obstacle while driving or lifting triggers a recoverable
  protective stop. Cancel, hold and deadman all stop both wheels and the
  lift. Hold requires 20 ms with every driven joint below 1e-4 rad/s or m/s,
  both TCP speeds below 1e-4 m/s and the norms of chassis linear and angular
  velocity below 1e-4 m/s and 1e-4 rad/s. Recovery approval belongs
  to the host. Missing heartbeats for 500 ms or failure to confirm a stop
  latches a fatal fault and requires restarting the driver. Chassis tilt
  greater than 5° from vertical also latches a fatal fault.
- `state` includes the layout, fixtures, simulator pose, lift and head positions, arm feedback
  and object truth. A vision host must strip `objects` and each gripper's
  `holding_id` before presenting state to the model.
- `hello.capabilities.force_control` is `true` (omitted on the standing G1
  driver). `move_ee` accepts optional `stop_on_contact_n` in `(0, 30]` N
  (strictly below the 5 N·m wrist torque reflex) as a guarded move whose
  peak TCP speed is capped at `GUARDED_EE_SPEED = 0.015 m/s`. External
  contact force is summed across `(active arm palm/fingers + currently held
  object/handle)` against external geoms outside the robot and held object,
  excluding internal finger–object pinch forces. Triggering stops via the
  unchanged confirmed `hold()`, and every `move_ee` returns
  `result: {"stopped_on_contact": <bool>, "contact_n": <peak external N>}`
  (guarded moves do not exempt hand contact with static furniture; existing
  collision-reflex, torque-reflex and unconfirmed-hold protections remain
  unchanged). `grip` accepts optional `width_m` in
  `[0, 0.08]` m and `max_force_n` in `(0, 40]` N, limiting pinch force via
  position-servo setpoint clamping (`ctrl >= q - max_force_n / GRIP_KP`)
  without mutating model actuator limits. Out-of-range or non-finite
  arguments are rejected without clamping.

## Private evidence

`--physics-log PATH` creates a new JSONL file. The first line records scene,
seed, perturbation profile and `mobile_base: true`. The required boolean
`kinematic_base` is `false` for the wheel-driven chassis and `true` for
the Isaac room before Track 2 lands. Each 2 ms step records the planar
`base` array, the full six-degree-of-freedom chassis pose in
`chassis.{pos,quat_wxyz}`, torso state, simulation time, TCP positions,
held IDs, drawer travel, object positions, tilts, speeds and peak hand
and non-hand contact forces in newtons.
The collision flags identify base and static contacts. A high release marks
loss of hand contact with a previously held object's bottom more than 50 mm
above the support below its center. Keep this unredacted stream private.

## Optional glass shatter visual proxy

`--shatter-glass` is off by default (`False`). When omitted, no shard bodies
are added to the MJCF and the scene, greeting, state and private physics log
are byte-for-byte unchanged.

When explicitly enabled on a room scene containing a fragile object, the driver
preallocates eight hidden, parked visual-proxy glass shards (`shard_<id>_0..7`)
outside the room walls using an isolated collision group (`contype=2`,
`conaffinity=2`) that collides with static room surfaces and other shards while
never colliding with the robot, other graspable items or triggering
`static_collision` / collision reflexes. The visual proxy is evaluated strictly
after each step's physical truth is written to `--physics-log`, using the shared
`RoomGlassRule` thresholds in [room_scenes.py](../tools/drivers/room_scenes.py)
aligned with `fragile_intact` in [rules.rs](../src/eval/room_tidy/rules.rs):
non-hand contact force `> 6 N`, tilt `>= 15°`, center height `< 0.68 m`, or a
high release (`> 50 mm` above support when leaving hand contact). On the first
violation, the intact object's visual appearance is hidden (`alpha = 0`) while
its rigid body continues simulating and logging physical truth normally, the
eight shards (each `original_mass / SHARD_COUNT`) are released from its pose
and velocity using the shared deterministic separation formula, and
`state.objects` marks the item with `shattered: true`. This is a visual proxy
only (not finite-element fracture mechanics, soft bodies, cloth or fluids) and
never alters `judge` scoring.

## Known limits

Under `nominal`, `mild` and `harsh`, `base` reports simulator pose. Under
`--perturb sim2real`, the driver adds uncalibrated simulation assumptions (not
identified from physical hardware): unified odometry drift (`C = T_est ·
T_true⁻¹` across `state.base`, `camera_info`, TCPs, `state.objects` and
`move_ee` while keeping static map priors, closed-loop `drive` control, `hold`,
`deadman` and `physics_log` on physical truth), per-camera hand-eye extrinsic
bias on `camera_info` only (rendering stays at true camera poses), and
100% depth holes on surfaces marked `depth: "transparent" | "specular"` in
[room_scenes.py](../tools/drivers/room_scenes.py).
The head pan/tilt inertias, PD gains and non-nominal arm link mass error
ranges (`±5%` in `mild`, `±10%` in `harsh` and `sim2real`) are uncalibrated
simulation assumptions rather than hardware system identification. Gravity
feedforward uses the static nominal model without integral trim or payload
estimation, so mass mismatch and grasped payloads leave steady-state joint
deflection. Apart from the central `4 mm` beveled carpet threshold and the
passive drive-wheel droop suspension (both uncalibrated simulation
assumptions), the model does not simulate walking or a steering fork. Static furniture
footprints conservatively enclose all parts of each piece. The sliding
drawer is reported separately in `fixtures`. With compliant finger pads
enabled, first-step normal force spikes on initial finger-to-object contact
during a guarded `move_ee` (`stop_on_contact_n` at `GUARDED_EE_SPEED = 0.015 m/s`)
drop substantially (for example, on `book_1` from ~4.33 N rigid to ~2.70 N at a
1 N threshold and ~3.10 N at a 3 N threshold, cleanly separating thresholds),
while residual first-step impact remains governed by the uncalibrated pad
compliance and fixed 2 ms step size; furthermore, placing a rigid held object
such as `glass_cup` onto a rigid wooden tabletop still involves direct
rigid-on-rigid bottom contact (trigger force ~5.36 N at 1 N and 3 N thresholds,
with `other_n` ~1.40 N remaining well below the 6 N fragile limit). When
`--shatter-glass` is enabled, the released glass shards are a visual proxy only
and do not collide with the robot or other graspable objects; meanwhile the
visually hidden original cup rigid body remains in the physics simulation so
the robot can still contact it.
