# MuJoCo AgileX PiPER (6-DOF Tabletop Arm)

> **MuJoCo simulation only; never tested on or run on physical hardware.**
>
> This driver declares `"simulated": true` and contains no SocketCAN, serial,
> TCP, or `piper_sdk` hardware code paths. Every measurement on this page was
> collected in CPU MuJoCo simulation and has never been tested on a physical
> AgileX PiPER arm.

[The driver](../tools/drivers/piper_mujoco_driver.py) simulates a 6-axis AgileX
PiPER lightweight arm with its coupled parallel two-finger gripper on a lit
tabletop bench. It implements the [stdio JSONL v1](driver-protocol.md) protocol
with `"simulated": true`, `"recover": true`, a 500 ms deadman timer, a single
shared confirmed-stop path, full-arm keep-out coverage, and a per-step private
physics log (`--physics-log`).

## Model, assets, and license

The robot description comes from the
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/agilex_piper)
`agilex_piper` model (`piper.xml`), derived from AgileX Robotics'
[`Piper_ros`](https://github.com/agilexrobotics/Piper_ros/tree/ros-noetic-no-aloha/src/piper_description/urdf)
URDF.

- **Model license**: **MIT License** (Copyright (c) 2024 RosenYin), preserved
  unmodified as `LICENSE` inside the local asset cache.
- **Menagerie packaging license**: **Apache License 2.0** (Google DeepMind).

No mesh files (`.stl` / `.obj`) are committed to this repository.
[`fetch_piper_assets.py`](../tools/drivers/fetch_piper_assets.py) downloads
`LICENSE`, `piper.xml`, and all 82 referenced mesh files (84 files, 33.0 MB
total, largest single file `assets/link2_31.obj` at 4.62 MB)
from pinned commit `c78175e250ba36b0c131b8886bdce64eb77bb22a`, verifies every
file's SHA-256 digest, and writes `SOURCE.txt` into
`~/.local/share/efferent-mujoco/menagerie/agilex_piper`. Set
`EFFERENT_PIPER_ASSETS` to override the cache directory. Verified files are not
downloaded again, and `urllib` honours `https_proxy` / `no_proxy`. The driver
refuses to start if any pinned file is missing or modified.

[`piper_scene.py`](../tools/drivers/piper_scene.py) edits the parsed XML in
memory only and reuses `franka_scene`'s shared bench `WORLD`, lighting, wood
texture, and visual dressing; files on disk remain untouched:

- **0.14 m mounting pedestal**: `base_link` is mounted at `(0, 0, 0.14)` m on a
  graphite bench pedestal above the `z = 0` tabletop. PiPER's physical `joint5`
  limit is `±1.22 rad` (`±70°`), so elevating the shoulder by 14 cm keeps
  top-down tabletop poses well inside `joint5`'s comfortable mid-range across
  `x ∈ [0.10, 0.48]` m, `y ∈ [-0.24, 0.24]` m, `z ∈ [0.005, 0.24]` m.
- **TCP frame**: mounted on `link6` at `pos = (0, 0, 0.130)` m with `z` pointing
  up out of the palm and `x` along the finger-closing axis, matching the
  tabletop gantry and Franka drivers. The finger pads span `75–135 mm` along
  `link6 +z`, placing the fingertips `5 mm` below the TCP and the palm capsule
  `~41 mm` above it.
- **Coupled symmetric gripper**: `joint7` (`[0, 0.035]` m) and `joint8`
  (`[-0.035, 0]` m) give a `0–70 mm` parallel stroke. A stiffened equality
  constraint (`joint8 = -joint7`) and a symmetric fixed tendon (`split`) driven
  at `kp = 1000 N/m`, `kv = 60`, `±40 N` provide balanced ~10.8 N pinch forces
  per finger on a 44 mm block while excluding self-collision between `link7` and
  `link8`.
- **Unclamped arm servos with torque reflexes**: joint `frictionloss` is cleared
  in memory so position servos settle cleanly below `1e-4 rad`, and arm servos
  set `forcelimited="false"` to avoid implicit-integrator wrist creep. The
  driver enforces protective torque reflexes at `30 N m` on joints 1–3 and
  `10 N m` on joints 4–6. All robot links retain Menagerie's `gravcomp="1"`;
  grasped payloads remain uncompensated.

The position servo adds a velocity lead of `kv / kp` seconds. Near the base,
a steep descent can turn joint 5 at over 1 rad/s. With a 0.1 s lead, the
command can exceed the tracking margin even while the joint follows the
planned path. Position gains are 450 N·m/rad on joints 1–3, 270 on joint 4
and 150 on joints 5–6. Keeping the respective damping gains at 30, 18 and
10 N·m·s/rad gives a common 0.067 s lead and reduces static deflection under
load. These gains are simulation tuning, not system-identified on hardware.

## Built-in scenes and tabletop compatibility

Select a scene with `--scene <name>`:

| Scene | Description |
|---|---|
| `default` | Single-arm tabletop sorting bench with `red_block` and `blue_block` (44 × 44 × 60 mm, 50 g each) and target zones `zone_a` (green) and `zone_b` (blue). |
| `keepout` | Single-arm transfer bench with `parcel` (orange), a central orange `hot_zone` (`keep_out`, `x ∈ [0.265, 0.375]`, `y ∈ [-0.05, 0.05]`, `z ∈ [0, 0.22]` m), and `target_zone` (green). |
| `<tabletop>` / `<path>.json` | Compatible with built-in [`mujoco_scenes.py`](../tools/drivers/mujoco_scenes.py) tabletop scenes (e.g. `a1_redirect`, `a2_fragile`, `d2_keepout`) and custom v1 `.json` scene files. |

Two cameras are served by `observe("image", {"camera": "<name>"})` as
`640 × 480` JPEG frames: `desk` (front-right working view) and `studio` (3/4
overview of the arm, pedestal, and bench).

## Run on a CPU

Install MuJoCo as in [mujoco.md](mujoco.md#run-on-a-cpu), fetch the pinned
AgileX PiPER assets, and run `efferent conformance` on both native scenes:

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_piper_assets.py

for scene in default keepout; do
  cargo run --bin efferent -- conformance \
    --driver-cmd "\"$EFFERENT_MUJOCO_PYTHON\" tools/drivers/piper_mujoco_driver.py --scene $scene"
done
```

Run the Python unit tests (offline by default; set `EFFERENT_PIPER_LIVE=1` to
step real MuJoCo physics) and the Rust live conformance tests:

```sh
python3 -m unittest tools.drivers.test_piper_driver
EFFERENT_PIPER_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_piper_driver
cargo test --test piper_conformance -- --ignored --nocapture --test-threads=1
```

## Commands, stops, reflexes, and keep-out coverage

`hello` declares `driver: "mujoco-piper"`, `robot: "agilex-piper"`,
`deadman_ms: 500`, `capabilities.simulated: true`, `capabilities.recover: true`,
and a conformance probe moving the TCP to `[0.22, 0.18, 0.18]` with
`hold_pos: "/tcp/pos"` and `grip close` as its conflict. One goal executes at a
time; every motion is planned up front and fails closed before moving.

- `move_ee`: `{"pos": [x, y, z]}` with optional unit `quat_xyzw` inside the
  safety box `x ∈ [0.10, 0.48]`, `y ∈ [-0.24, 0.24]`, `z ∈ [0.005, 0.24]` m.
  Straight-line minimum-jerk profile (`0.20 m/s`, `0.90 m/s²`, `1.50 rad/s`)
  sampled every 20 ms with 6 × 6 damped least squares IK. Paths are rejected up
  front on unreachable targets, near-singularities (`σ_min < 0.02`), joint
  limits (`10 mrad` margin), table dips (`tcp.z < 5 mm` or `link4`/`link5`/
  `link6` below `50 mm`), or excessive joint velocity.
- `move_j`: `{"q": [6 rad]}` on a synchronized minimum-jerk profile scaled by
  35 % of joint speed/acceleration limits, checked against joint limits and
  table clearance along every sample.
- `grip`: `{"action": "open" | "close"}` at `45 mm/s` per finger (`0–70 mm`
  total opening).
- `recover`: clears a `"recoverable"` protective stop only after re-confirming
  that all 8 joints and the TCP are stationary. Always refuses `"fatal"` faults.

Safety invariants:

- **Single shared `hold()` path**: `cancel`, protective reflexes
  (`collision reflex`, `torque reflex`, `blocked`), `deadman timeout`, physics
  exceptions, and stdin `EOF` all run the same `hold()` routine. Joints
  decelerate at datasheet acceleration limits with velocity feed-forward, latch
  position targets immediately at the end of braking so uncompensated payloads
  cannot creep under damping alone, and must hold **all 8 active joints (6 arm +
  2 finger) and the TCP below `1e-4` rad/s (m/s)** for 10 consecutive steps
  (20 ms) within 1.0 s of simulated time. Failing to confirm latches a permanent
  `"fault": "fatal"` (`"hold not confirmed"`).
- **Full-arm keep-out coverage**: `keepout_geoms()` includes all 10 active robot
  collision geometries (`link1` through `link6`/`palm` plus all four finger pad
  boxes on `link7` and `link8`), not just the gripper. Both `test_piper_driver.py`
  and `--physics-log` verify forearm (`link3`) intrusions while the TCP and all
  hand/finger geometries stay clear of the keep-out volume.

## Official hardware SDK protocol alignment (`agilexrobotics/piper_sdk`)

The table below maps Efferent stdio JSONL v1 operations to the official AgileX
PiPER CAN v2 protocol implemented in
[`agilexrobotics/piper_sdk`](https://github.com/agilexrobotics/piper_sdk)
(`C_PiperInterface_V2`). **This mapping is reference documentation only; the
simulation driver does not import `piper_sdk` or open any CAN interface.**

| Efferent JSONL v1 op / event | `piper_sdk` (`C_PiperInterface_V2`) call | CAN ID(s) | Units / payload & safety notes |
|---|---|---|---|
| `move_ee` (Cartesian pose) | `MotionCtrl_2(ctrl_mode=0x01, move_mode=0x00/0x02, move_spd_rate_ctrl, is_mit_mode=0x00)` + `EndPoseCtrl(X, Y, Z, RX, RY, RZ)` | `0x151`, `0x152`–`0x154` | `0.001 mm` position, `0.001°` Euler angles (`MOVE_P=0x00` or linear `MOVE_L=0x02`). Must validate workspace, IK, and speed cap before sending. |
| `move_j` (6-axis joint target) | `MotionCtrl_2(ctrl_mode=0x01, move_mode=0x01, move_spd_rate_ctrl, is_mit_mode=0x00)` + `JointCtrl(j1, j2, j3, j4, j5, j6)` | `0x151`, `0x155`–`0x157` | `0.001°` per joint (`MOVE_J=0x01`), enforced inside hardware joint limits before transmission. |
| `grip` (`open` / `close`) | `GripperCtrl(gripper_angle, gripper_effort, gripper_code=0x01, set_zero=0x00)` | `0x159` | `gripper_angle` in `0.001 mm` (`0..70000` for `0–70 mm`), `gripper_effort` in `0.001 N·m` (`0..5000`). |
| `cancel` / protective stop / `deadman` / `EOF` | `EmergencyStop(0x01)` (wrapper over `MotionCtrl_1(emergency_stop=0x01, track_ctrl=0x00, grag_teach_ctrl=0x00)`) or trajectory stop `MotionCtrl_1(..., track_ctrl=0x06, ...)` | `0x150` | `0x01` triggers rapid emergency stop. A real hardware bridge **must** poll `GetArmHighSpdInfoMsgs()` and confirm all 6 motor speeds are near zero before replying `canceled`; otherwise return an error and latch fatal. |
| `recover` (clear recoverable stop) | `EmergencyStop(0x02)` (`MotionCtrl_1(emergency_stop=0x02, 0x00, 0x00)`) + `GripperCtrl(angle, effort, gripper_code=0x03, set_zero=0x00)` + `EnableArm(7, 0x02)` | `0x150`, `0x159`, `0x471` | `emergency_stop=0x02` resumes from soft stop; `gripper_code=0x03` enables and clears gripper fault; `EnableArm(7, 0x02)` re-enables all 6 arm joints + gripper. Must confirm healthy `GetArmStatus()` (`0x2A1`) and must **never** clear a fatal or physical E-stop latch. |
| Fatal fault / shutdown | `EmergencyStop(0x01)` + `DisableArm(7, 0x01)` | `0x150`, `0x471` | Latches `"fault": "fatal"` in the driver until restart and operator inspection at the arm. |
| `observe("state", {})` | `GetArmStatus()`, `GetArmEndPoseMsgs()`, `GetArmJointMsgs()`, `GetArmGripperMsgs()`, `GetArmHighSpdInfoMsgs()`, `GetArmLowSpdInfoMsgs()` | `0x2A1`, `0x2A2`–`0x2A7`, `0x2A8`, motor feedback IDs | Maps joint angles (`0.001°` → rad), motor speeds (`0.001 rad/s` → rad/s), end pose (`0.001 mm`/`0.001°` → m + `quat_xyzw`), gripper stroke (`0.001 mm` → m), and FOC/driver fault bits into Efferent's `state` and `fault` model. |

## CPU measurements

Measured on an Ubuntu 24.04 Linux host with Python 3.12, MuJoCo 4.2.0, and
OSMesa (`MUJOCO_GL=osmesa`):

- **Startup to `hello`**: median **`0.92 s`** across 5 fresh launches.
- **`efferent conformance`**: passed all 8 active checks (`hello`,
  `unknown_goal_fails_closed`, `unsupported_command_fails_closed`,
  `cancel_confirms_hold`, `cancel_hold_drift`,
  `busy_or_braking_refuses_conflicts`, `deadman_latch`, `deadman_stop`) and
  skipped `cancel_by_id_does_not_affect_other_goals` (single active goal design)
  in both `default` and `keepout`.
- **Free probe cancel (5 fresh processes, cancelled at 600 ms, peak `0.742 rad/s`)**:
  median cancel confirmation **`362.4 ms`** (max `362.6 ms`; individual runs:
  `362.4`, `362.5`, `362.4`, `339.7`, `362.6 ms`), maximum 1 s TCP drift
  **`0.0026 mm`** (`0.0025–0.0026 mm`), every reply returning `confirmed: true`.
- **50 g payload lift cancel (5 fresh processes, `red_block` grasped and lifted,
  cancelled at 600 ms, peak `0.670 rad/s`)**: median cancel confirmation
  **`550.5 ms`** (max `554.0 ms`; individual runs: `544.4`, `554.0`, `552.5`,
  `550.5`, `544.4 ms`), maximum 1 s TCP drift **`0.0022 mm`**
  (`0.0022 mm` across all 5 runs), with **5/5** blocks held cleanly throughout.

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the full joint speeds (3.14 rad/s on joints 1–3, 3.92
rad/s on 4–6), never more. With `contact_ok` a joint counts as blocked only
beyond 0.35 rad of tracking error and links 4–6 and both fingers may touch the
scene's free objects. The bench and base reflex, self-contact, the 30/10 N m
torque reflex, the deadman and keep-outs are unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 1.0 m/s to [0.22, 0.18, 0.18], cancelled halfway at 0.67
  m/s. The hold confirmed after 464 ms; braking distance 79.5 mm.
- `k2_strike_apple`: fingers closed, x 0.24 → 0.46 at z = 0.045 and 0.5 m/s
  sent `red_apple` 1.52 m (peak 24.5 N); `green_apple` did not move. At 0.7 m/s
  the path is refused for joint speed.

## Limits

- **Simulation only**: no `piper_sdk`, SocketCAN, or physical AgileX PiPER
  hardware bridge is included; gains, reflex thresholds, and settling times are
  not calibrated against physical PiPER firmware.
- **No collision-aware path planning**: `move_ee` and `move_j` follow straight
  Cartesian or joint-space minimum-jerk paths with up-front limit, singularity,
  and table checks, relying on runtime reflexes and keep-out monitoring for
  obstacles.
- **Wall-clock pacing**: physics steps against monotonic wall time like the
  other MuJoCo drivers and can lag under heavy CPU load. Only Linux CPU
  rendering with OSMesa was tested.
