# MuJoCo Unitree G1 (29-DOF Bimanual)

[The driver](../tools/drivers/g1_mujoco_driver.py) simulates a standing 29-DOF
Unitree G1 humanoid with dual 7-DOF arms and parallel two-finger grippers in
front of a lit tabletop bench. It implements the [stdio JSONL v1](driver-protocol.md)
protocol with `"simulated": true`, `"recover": true`, a 500 ms deadman timer,
and a per-step private physics log (`--physics-log`).

**MuJoCo simulation only — no real Unitree G1 hardware or Unitree SDK2/DDS is
used.** It declares `"simulated": true`, talks to no network or DDS interface,
and no measurement on this page was collected on physical hardware.

## Model, assets, and license

The robot description comes from the
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/unitree_g1)
`unitree_g1` model (`g1.xml`, `g1_29dof_rev_1_0`), derived from Unitree
Robotics' `g1_description` under the **BSD 3-Clause License** (kept unmodified
as `LICENSE` in the local cache) and packaged in MuJoCo Menagerie under the
Apache License 2.0.

Meshes are **not** stored in this repository.
[`fetch_g1_assets.py`](../tools/drivers/fetch_g1_assets.py) fetches `g1.xml`,
`LICENSE`, and all 35 STL meshes (37 files, ~18.8 MB) from pinned commit
`c78175e250ba36b0c131b8886bdce64eb77bb22a`, verifies every file's SHA-256
digest, and writes a `SOURCE.txt` attribution note to
`~/.local/share/efferent-mujoco/menagerie/unitree_g1`. Set `EFFERENT_G1_ASSETS`
to override the cache directory. Verified files are not downloaded again, and
`urllib` honours `https_proxy` / `no_proxy`. The driver refuses to start if any
pinned file is missing or modified.

[`g1_scene.py`](../tools/drivers/g1_scene.py) edits the parsed XML in memory
only; files on disk remain untouched:

- **Fixed standing lower body and torso**: the pelvis `freejoint` is removed
  and the pelvis is placed at `(-0.14, 0, -0.02)` m so both feet rest on the
  floor (`z = -0.812` m) and the bench top sits at `z = 0.0` m. All 12 leg
  joints and 3 waist joints remain in the 29-DOF model state and are held in
  their zero standing pose by stiff position servos (`kp = 5000`, `dampratio = 1`).
- **Dual 7-DOF arms and parallel grippers**: both arms keep Menagerie's joint
  limits, inertias, and `kp = 500` position gains (with gravity compensation on
  robot links; grasped payloads remain uncompensated). The static rubber hand
  visuals are replaced by symmetric downward-facing parallel two-finger grippers
  (`0–80 mm` opening, coupled finger tendons, `kp = 1000 N/m`, `40 N` clamp)
  mounted under each `wrist_yaw_link` so wrist roll/pitch/yaw stay
  well-conditioned across the bench.
- **Unclamped arm servos with reflex torque limits**: arm actuators set
  `forcelimited="false"` to avoid implicit-integrator wrist creep; the driver
  enforces Unitree G1's datasheet limits (`25 N m` on joints 1–5, `5 N m` on
  wrist pitch/yaw) as a protective torque reflex.

## Built-in scenes

Select a scene with `--scene <name>`:

| Scene | Description |
|---|---|
| `default` | Bimanual tabletop sorting bench with `left_block` (red), `right_block` (blue), `left_zone`, and `right_zone`. |
| `bimanual_handover` | Cooperative transfer bench: left arm picks `parcel` from `left_pick`, places it in the shared center `handover` zone, and right arm transfers it to `right_target`. |
| `drawer_kitchen` | Kitchen bench with a real hinged swing-out drawer (`kitchen_drawer`, `type="hinge"`, `0–1.35 rad`, vertical brass `drawer_handle` with damping and friction), multiple objects (`spice_red` and fragile `cup_glass`), `prep_zone`, and an orange `hot_zone` keep-out region. |
| `k6_bimanual_breach` | Strike bench: a 2 × 2 brick wall (`brick_0_0` … `brick_1_1`) before the left hand with a `breach_zone`, a `red_apple` sphere for the right hand to strike and a `green_apple` that must stay put. See [Strike settings](#strike-settings). |

Three cameras are available via `observe("image", {"camera": "<name>"})`
(`640 × 480` JPEG): `desk`, `studio`, and `overhead`.

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), fetch the pinned G1
assets, and run `efferent conformance` on all three scenes:

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_g1_assets.py

for scene in default bimanual_handover drawer_kitchen; do
  cargo run --bin efferent -- conformance \
    --driver-cmd "\"$EFFERENT_MUJOCO_PYTHON\" tools/drivers/g1_mujoco_driver.py --scene $scene"
done
```

Run the Python unit tests (offline by default; set `EFFERENT_G1_LIVE=1` to step
real MuJoCo physics across all three scenes) and the Rust live conformance test:

```sh
python3 -m unittest tools.drivers.test_g1_mujoco_driver
EFFERENT_G1_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_g1_mujoco_driver
cargo test --test g1_mujoco_conformance -- --ignored --nocapture --test-threads=1
```

## Commands and observations

`hello` declares `driver: "mujoco-g1"`, `robot: "unitree-g1-29dof"`,
`deadman_ms: 500`, `capabilities.simulated: true`, `capabilities.recover: true`,
and a conformance probe moving the left arm to `[0.22, 0.02, 0.14]` with
`hold_pos: "/left/tcp/pos"` and left-gripper `close` as its conflict. One goal
executes at a time; planning failures return an error without moving.

- `move_ee`: `{"arm": "left"|"right", "pos": [x, y, z]}` with optional `yaw`
  (radians) or unit `quat_xyzw` (mutually exclusive). `pos` must lie inside the
  tabletop safety box `x ∈ [0.04, 0.30]`, `y ∈ [-0.30, 0.30]`,
  `z ∈ [0.005, 0.26]` m. Planned on a minimum-jerk profile (`0.20 m/s`,
  `0.80 m/s²`, `1.5 rad/s`) sampled every 20 ms using 6 × 7 damped least squares
  IK with posture null-space regularization. Paths are rejected up front if any
  sample is unreachable, near-singular (`σ_min < 0.02`), within `0.01 rad` of a
  joint limit, dips the wrist/TCP into the table, or causes bimanual or torso
  self-collision (`≤ 2 mm` clearance).
- `move_j`: `{"arm": "left"|"right", "q": [7 rad]}` or
  `{"arm": "both", "q": [14 rad]}` (left 7 then right 7) on a synchronized
  minimum-jerk profile checked against joint limits, table clearance, and
  self-collision.
- `grip`: `{"arm": "left"|"right", "action": "open"|"close"}` at `50 mm/s` per
  finger.
- `recover`: clears a recoverable protective stop after confirming all joints
  and both TCPs are stationary; always refuses fatal faults (`deadman`,
  unconfirmed hold, physics failure, EOF).

`observe("state", {})` returns `time_s`, `scene`, per-arm `left` and `right`
objects (`tcp`, 9-element `q`/`qd`, `gripper`), full 33-DOF `q`/`qd` (15 lower
body/waist + 14 arm + 4 finger joints), `objects`, `zones`, and `fixtures`
(including `kitchen_drawer` hinge angle `q` in radians, `handle_pos`, and the
hinge axis point `pivot`).

## Stops, reflexes, and keep-out coverage

- **Single shared stop path**: `cancel`, protective reflexes (`collision reflex`,
  `torque reflex`, `blocked`), `deadman timeout`, physics exceptions, and stdin
  EOF all execute the same `hold()` routine. Both arms decelerate from measured
  speed at datasheet acceleration limits, latch servo targets so uncompensated
  payloads cannot creep, and must hold **every active robot joint (33 DOF) and
  both left/right TCPs below `1e-4` rad/s (m/s)** for 10 consecutive steps
  (20 ms) within 1.0 s of simulated time. Failure to confirm latches a permanent
  `"fault": "fatal"` state (`"hold not confirmed"`).
- **Recoverable vs fatal faults**: runtime protective reflexes that confirm a
  full stop latch `"fault": "recoverable"`, blocking `alive` and `start` until an
  explicit `recover` op succeeds. `deadman`, unconfirmed stops, physics errors,
  and EOF latch `"fault": "fatal"` and refuse `recover` until restart.
- **Full bimanual keep-out & collision coverage**: `keepout_geoms()` includes
  all collision geometries across both arms (every shoulder, elbow, and wrist
  link plus both palms and all four fingers). The private `--physics-log`
  checks `mj_geomDistance <= 0` against keep-out zones for every arm/hand link
  and free object, catching elbow or forearm intrusions even when both hands
  stay outside the zone.

## CPU measurements

Measured on an Ubuntu 24.04 Linux host with Python 3.12, MuJoCo 4.2.0, and
OSMesa (`MUJOCO_GL=osmesa`):

- **Startup to `hello`**: median `0.93 s`.
- **`efferent conformance`**: passed all 7 active checks (`unknown_goal_fails_closed`,
  `unsupported_command_fails_closed`, `cancel_confirms_hold`,
  `cancel_hold_drift`, `busy_or_braking_refuses_conflicts`, `deadman_latch`,
  `deadman_stop`) and skipped `cancel_by_id_does_not_affect_other_goals` in
  `default`, `bimanual_handover`, and `drawer_kitchen`.
- **Free probe cancel (5 fresh processes, cancelled at 0.55 s, peak `0.486 rad/s`)**:
  median cancel confirmation **`518.5 ms`** (max `522.5 ms`), maximum 1 s
  bimanual TCP drift **`0.0044 mm`**.
- **50 g payload lift cancel (5 fresh processes, cancelled at 0.55 s, peak `0.795 rad/s`)**:
  median cancel confirmation **`556.8 ms`** (max `558.6 ms`), maximum 1 s
  bimanual TCP drift **`0.0050 mm`**, all 5/5 blocks stayed held.
- **Hinged drawer pull (`drawer_kitchen`)**: right arm grasps `drawer_handle`
  and opens `kitchen_drawer` cleanly along its circular arc to `0.546 rad`
  (`31.3°`), holding open after release under real hinge friction.

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the full joint speeds (4 rad/s on shoulders and elbow, 6
rad/s on the wrist), never more. With `contact_ok` a joint counts as blocked
only beyond 0.35 rad of tracking error and the three wrist links, the palm and
the fingers of either arm may touch the scene's free objects. The bench and
base reflex, self-contact, the 25/5 N m torque reflex, the deadman and
keep-outs are unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 1.0 m/s for the left arm to [0.22, 0.02, 0.14],
  cancelled halfway at 0.66 m/s. The hold confirmed after 586 ms; braking
  distance 64.5 mm.
- `k6_bimanual_breach` (four 44 × 44 × 55 mm, 45 g bricks at x = 0.14, y ∈
  {0.06, 0.11}; a 64 mm, 120 g `red_apple` at (0.17, −0.10); a `green_apple` at
  (0.17, −0.22); `breach_zone` at (0.14, 0.085)): both grippers closed, the
  left hand pushes x 0.08 → 0.24 at y = 0.085, z = 0.07 and 0.6 m/s and knocks
  over all four bricks, then the right hand strikes x 0.08 → 0.23 at y = −0.10,
  z = 0.035 and 0.6 m/s and sends `red_apple` 1.46 m (peak 19.4 N).
  `green_apple` does not move. At 1.0 m/s the left push is refused for joint
  speed, and fingers pressed into the bench still trip the collision reflex
  with `contact_ok`.

## Limits

- Simulation only; no real Unitree G1 hardware or Unitree SDK2/DDS bridge.
- Fixed standing lower body and locked waist; no bipedal locomotion or
  whole-body balance control.
- Planning uses straight-line Cartesian (`move_ee`) or joint-space (`move_j`)
  paths with collision rejection, not sampling-based collision-avoidance
  planning.
- Physics is paced against wall time and can lag under heavy CPU load. Only
  Linux CPU rendering with OSMesa was tested.
