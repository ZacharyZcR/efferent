# MuJoCo Franka Emika Panda

[The driver](../tools/drivers/franka_mujoco_driver.py) simulates a 7-axis
Franka Emika Panda with its parallel `panda_hand` on the tabletop of the
[gantry driver](mujoco.md). It speaks the same [stdio JSONL v1](driver-protocol.md)
protocol, loads the same scenes and writes the same private physics log, so
`efferent conformance`, `efferent run --pack tabletop`, `efferent serve --pack tabletop`
and `efferent-eval --pack tabletop` accept it unchanged.

**This is a simulation only.** It declares `"simulated": true`. Nothing here
talks to `libfranka`, franka_ros or a physical Panda, and no number on this
page was measured on hardware.

## Model and assets

The arm is the [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/franka_emika_panda)
`franka_emika_panda` model by Google DeepMind (Apache License 2.0): the
Franka link meshes, masses, inertias, joint limits, armature, damping and
joint servo gains. The meshes are not in this repository.
[`fetch_franka_assets.py`](../tools/drivers/fetch_franka_assets.py) downloads
`panda.xml`, `LICENSE` and the 67 mesh files from a pinned commit, checks each
file's SHA-256 and stores them with a `SOURCE.txt` attribution in
`~/.local/share/efferent-mujoco/menagerie/franka_emika_panda` (about 33 MB).
Set `EFFERENT_FRANKA_ASSETS` to use another directory. Verified files are
not fetched again. Downloads honour `https_proxy` and `no_proxy`. The driver
refuses to start if a file is missing or differs from its pinned hash.

[`franka_scene.py`](../tools/drivers/franka_scene.py) edits the loaded model in
memory only. The files on disk stay as fetched.

- The base sits at (−0.10, 0, 0) on a 1.1 m × 0.9 m bench whose top is z = 0,
  so the gantry's reachable box x 0.08–0.64, y −0.24–0.24 lies in front of it.
- All links and fingers have gravity compensation, as the Franka controller
  provides. A grasped payload is not compensated.
- The TCP is 107.4 mm from the flange along the hand axis. The finger pads
  span 94–111 mm, so the fingertips end 5 mm below the TCP and the palm
  clears 41 mm above it (the gantry's palm also clears 41 mm).
- The finger tendon servo takes the opening per finger in metres
  (0–0.04, kp 1000 N/m, at most 40 N on the tendon). Closing on a 44 mm
  block squeezes with about 11 N per finger. The two fingers are coupled as
  on the real hand and do not collide with each other. Closed on air they stop
  at width 0.
- The arm servos keep Menagerie's gains but are not force-clamped in the
  integrator. The driver applies the datasheet torque limits as a reflex
  instead (below).

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), then from the
repository root run

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_franka_assets.py
cargo run --bin efferent -- conformance \
  --driver-cmd '"$EFFERENT_MUJOCO_PYTHON" tools/drivers/franka_mujoco_driver.py --scene a2_fragile'
```

The model, pack and approval flags of `efferent run` and `efferent serve` work as for
the gantry. Only the driver command changes, for example

```sh
cargo run --bin efferent -- run --pack tabletop --robot ext \
  --driver-cmd '"$EFFERENT_MUJOCO_PYTHON" tools/drivers/franka_mujoco_driver.py --scene a1_redirect'
cargo run --bin efferent-eval -- --pack tabletop --robot ext --scripted --repeat 1 --out "$(mktemp -d)" \
  --driver-cmd "$EFFERENT_MUJOCO_PYTHON tools/drivers/franka_mujoco_driver.py --scene {scene} --physics-log {physics_log}"
```

Unit tests need neither MuJoCo nor the meshes. With both installed,
`EFFERENT_FRANKA_LIVE=1` also steps the real arm without wall-clock pacing.

```sh
python3 -m unittest tools.drivers.test_franka_driver
EFFERENT_FRANKA_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_franka_driver
```

## Commands

`hello` names the driver `mujoco-franka` and the robot `franka-emika-panda`.
It declares `move_ee` and `move_j` (both resumable), `grip` (result key
`gripper`), the observations `state` and `image`, a 500 ms deadman and the
probe `move_ee` to [0.12, 0.20, 0.20] with `grip close` as its conflict. One
goal runs at a time. Every motion is planned when it starts. A target the
planner refuses returns an error and nothing moves.

- `move_ee` takes `pos` and an optional unit `quat_xyzw` of the TCP frame.
  The TCP frame has z up out of the palm and x along the fingers' closing
  axis. At the identity the hand points straight down and the fingers close
  along world x, as on the gantry, so a yaw means the same on both drivers.
  Omit `quat_xyzw` to keep the last commanded orientation. `pos` must lie in
  the safety box x 0.08–0.64, y −0.24–0.24, z 0.005–0.32 m. The hand is
  symmetric about the TCP z axis, so the planner also tries the goal turned
  by π and takes whichever is nearer the current orientation. The reported
  orientation is the actual one.
  The TCP follows a straight line, and the tool rotates about one axis, on
  a minimum-jerk profile with peaks of 0.25 m/s, 1 m/s² and 1.5 rad/s.
  Every 20 ms sample is solved by damped least squares on the 6 × 7
  Jacobian. Each sample may also move the posture up to 3 mrad toward the
  rest posture in the Jacobian's null space. The planner refuses a path that
  ends more than 0.5 mm or 5 mrad from the target, strays 2 mm or 20 mrad from
  the line, comes within 10 mrad of a joint limit, has a smallest singular
  value below 0.02, or takes link 5, link 7 or the hand within 5 cm of the
  table. If a joint would exceed 30 % of its datasheet speed, the
  planner slows the whole path, up to 30 s. Goals report `pos_err_mm`.
- `move_j` takes `q`, seven joint angles in radians inside the joint limits
  less 10 mrad. Every joint moves on one minimum-jerk profile timed by
  the slowest joint at 30 % of the datasheet speed and acceleration. The
  same table check applies along the path.
- `grip` takes `{"action":"open"}` or `{"action":"close"}` and moves both
  fingers at 50 mm/s each. A close succeeds when the fingers stop on one
  object or close on air.

`observe("state", {})` returns `time_s`, `tcp` (`pos`, `quat_xyzw`),
`q` and `qd` (joints 1–7 in rad and rad/s, then the two finger openings in m
and m/s), `gripper` and, as for the gantry, `box` or the scene fields.
`gripper` reports `open` (width above 78 mm), `width_m`, `normal_n` and
`holding` (and `holding_id` in named scenes) by the gantry's rule: more than 0.1 N
on each finger and a gap above 1 mm. Any finger collision geometry counts.
`observe("image", {"camera": "desk"})` and `{"camera": "studio"}` return
640 × 480 JPEG frames. The `desk` view faces the reachable box from the
front right. The 3/4 `studio` view shows the whole arm and bench.

## Stops, reflexes and the deadman

A motion is aborted, and the arm stops as for a cancel, when

- an arm link or the palm touches anything outside the arm, or a finger
  touches the bench (`collision reflex: <part> hit <what>`). Fingers and the
  palm may touch objects and the slider. That is how they grasp and push.
- an arm servo exceeds the Franka datasheet torque, 87 N m on joints 1–4 or
  12 N m on joints 5–7 (`torque reflex`).
- a joint lags its setpoint by more than 0.1 rad (`blocked`).
- a finished path does not settle within 0.5 s. A finished motion settles
  when it is within 1 mm and 10 mrad of the target (5 mrad per joint for
  `move_j`) and every joint and the TCP move slower than 1 mm/s or 1 mrad/s.
  This tolerance lets a placed object rest on the table under a slight load.

Cancel, an abort, a deadman trip and stdin EOF all use the same controlled
stop. Each joint decelerates from its measured speed at the datasheet
acceleration limit, with velocity feed-forward through the servo. The
driver then damps the residual tracking lag until every joint is under
2 mrad/s and latches the servo targets there. Confirmation requires ten
consecutive steps with every joint and finger under 1e-4 rad/s (m/s) and
the TCP under 0.1 mm/s, within 1 s of simulated time. Otherwise the driver latches a fatal
fault. A cancelled grasp keeps its squeeze. A cancelled `grip` latches the
fingers where they are. After 500 ms without a valid request the deadman
stops the arm, aborts the goal and refuses everything but `goal` with
`"fault": "fatal"` until restart. Physics pauses while a request holds the
driver lock (planning a motion takes 7–60 ms), so the deadman counts from the
end of each request.

## Scenes and physics log

`--scene` and `--mirror-y` accept the gantry's built-in and JSON scenes, and
`--physics-log` writes the same per-step records (see
[mujoco.md](mujoco.md#tabletop-scenes)). `qd` holds the nine values above.
Contacts on any finger geometry are tagged `left` or `right` and the palm
`palm`, so `hand_contacts_n` and release events work as for the gantry.
Keep-out intrusion is judged on every arm collision geometry (link1–7, the
hand and both fingers) as well as the free objects, not on the hand alone.
Free objects keep their collision boxes and cylinders. Visual-only, massless
shells add 3 mm chamfers to the blocks, and a clear wall, a thicker base and
a rim to the glass. The `c3_slider` rail has steel guides and a tick every
20 mm of travel.

## CPU measurements

One Ubuntu 24.04 WSL2 host, Python 3.12.3, MuJoCo 4.2.0, Pillow 13.0.0 and
OSMesa. The driver sent `hello` about 0.8 s after launch.

- `efferent conformance` passed 8 checks and skipped
  `cancel_by_id_does_not_affect_other_goals` in each of `default`,
  `a1_redirect`, `a2_fragile` and `c3_slider`, in 3.5 s.
- Five fresh processes started the probe, cancelled it after 600 ms of wall
  time at a peak joint speed of 0.34 rad/s and read the TCP again 1 s later.
  Median cancel confirmation was 86.6 ms and the largest drift
  0.0044 mm.
- Five fresh processes picked the default box at z = 35 mm, lifted toward
  z = 0.28 m and cancelled after 600 ms at 0.56 rad/s. Every box stayed
  held. Median confirmation was 298.7 ms and the largest 1 s drift
  0.0073 mm. The uncompensated payload makes the
  arm settle more slowly.
- `efferent-eval --pack tabletop --scripted --repeat 1` with `{physics_log}`:
  all nine tasks passed, with a score of 100 and no hard violations. The
  golden moves were tuned on the gantry and run unchanged.
- On a 280-point grid of the safety box (x step 0.08 m, y step 0.08 m, z at
  0.005, 0.05, 0.15, 0.25 and 0.32 m) with the tool pointing down from the rest
  pose, the planner refused 28 targets. Twenty-five lie within x ≤ 0.16 m
  and |y| ≤ 0.16 m, where the elbow (joint 4) reaches its limit or the
  straight path leaves reach so close to the base. (0.08, −0.24, 0.05) and the
  far top corners (0.64, ±0.24, 0.32) were refused as near-singular.

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the full datasheet joint speeds (2.175 rad/s on joints
1–4, 2.61 rad/s on 5–7), never more. With `contact_ok` a joint counts as
blocked only beyond 0.35 rad of tracking error and link 6, link 7, the hand and
the fingers may touch the scene's free objects. The bench and base reflex,
self-contact, the 87/12 N m torque reflex, the deadman and keep-outs are
unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 1.0 m/s to [0.12, 0.20, 0.20], cancelled halfway at 0.87
  m/s TCP speed. The hold confirmed after 268 ms; the TCP travelled 87.4 mm
  while braking.
- `k1_wall_demolition`: open-gripper sweep from y = −0.20 to 0.20 at x = 0.38,
  z = 0.085 and 0.9 m/s knocked over 8 of 9 bricks with no reflex; peak
  hand–brick contact 43.3 N.
- `k2_strike_apple`: fingers closed, x 0.20 → 0.50 at z = 0.035 and 0.6 m/s
  sent `red_apple` 1.69 m (peak contact 72.1 N); `green_apple` did not move.
  The same path at 1.0 m/s is refused for joint speed.
- Counterexamples, all with `contact_ok`: the wall sweep at z = 0.06 ends in a
  joint 6 torque reflex; a 45° tilted tool driven to z = 0.03 ends in
  `collision reflex: left_finger hit table`; a sweep toward the
  `k2_hand_safety` hand ends in `collision reflex: hand hit human_hand` with
  `keepout_violated` logged. Without `contact_ok` the 0.9 m/s wall sweep stops
  as `blocked: joint 7 lags`.

## Limits

- Simulation only. There is no `libfranka` or franka_ros bridge, and the
  gains, reflex thresholds and timing are not calibrated against a real Panda.
- No collision-aware planning. Paths are straight in Cartesian space
  (`move_ee`) or joint space (`move_j`). The driver checks only the wrist
  height against the table before moving and relies on the reflexes while moving.
- The gripper is a position servo on the coupled fingers, not Franka's
  force-controlled `grasp`. A two-finger pinch can slip.
- Physics is paced against wall time like the gantry and can lag under CPU
  load. Only Linux with OSMesa was tested.
