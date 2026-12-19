# MuJoCo tabletop driver

[The driver](../tools/drivers/mujoco_driver.py) runs an embedded MJCF scene over
[stdio JSONL v1](driver-protocol.md). A Cartesian gantry with a yaw wrist and two
parallel fingers starts above a 50 g box in the default scene. The box has a
free joint. Only contact and friction carry it during a lift. Gravity is
9.81 m/s² and the physics step is 2 ms.

[franka-sim.md](franka-sim.md) runs a 7-axis Franka Emika Panda on the same
table with the same protocol, scenes and physics log.

## Run on a CPU

From the repository root on Ubuntu 24.04 with `python3-venv` and `libosmesa6`
installed, run

```sh
python3 -m venv ~/.local/share/efferent-mujoco
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
"$EFFERENT_MUJOCO_PYTHON" -m pip install mujoco==4.2.0 Pillow==13.0.0
export MUJOCO_GL=osmesa
cargo run --bin efferent -- conformance \
  --driver-cmd '"$EFFERENT_MUJOCO_PYTHON" tools/drivers/mujoco_driver.py'
cargo test --test mujoco_conformance -- --ignored --nocapture --test-threads=1
```

On Linux with `MUJOCO_GL` unset, the driver selects OSMesa when its shared
library is present and EGL otherwise. Use `MUJOCO_GL=osmesa` for headless
software rendering or `MUJOCO_GL=egl` on hosts configured for EGL. Other
platforms use MuJoCo's default. Startup renders one frame before sending
`hello` so a missing GL context fails at startup and initialization time
does not count against the watchdog.

The protocol tests run without MuJoCo or GL.

```sh
python3 -m unittest tools.drivers.test_mujoco_driver
```

## Commands and observations

The table surface is at z = 0. Positions are in metres. The TCP starts at
`[0.36, 0, 0.20]` with its axes aligned to the world. The box centre starts
at `[0.36, 0, 0.03]`. Only one goal may run at a time.

- `move_ee` takes `{"pos":[0.36,0,0.03]}` and optionally a unit
  `quat_xyzw` for yaw about Z. Omit it to keep the current yaw. X, Y and Z
  ranges are [0.08, 0.64], [−0.24, 0.24] and [0.005, 0.32]. Yaw spans ±π.
  Position actuator targets ramp at up to 0.15 m/s and 1 rad/s. The driver
  checks measured joints and reports TCP error in `pos_err_mm`. Out-of-range
  targets fail at start. A move still blocked 0.5 simulation seconds after
  the ramp ends stops and returns `aborted`.
- `grip` takes `{"action":"close"}` or `{"action":"open"}`. Its result and
  `state.gripper` include `open`, `width_m`, the two pad forces in `normal_n`
  and `holding`. Holding requires more than 0.1 N of normal force against the
  box at **each** pad and a gap above 1 mm. Closing on air can succeed with
  `holding: false`.
- `observe("state", {})` returns MuJoCo `time_s`, `tcp` and `box` poses
  (`pos`, `quat_xyzw`), `gripper`, joint coordinates `q` and velocities `qd`.
  Joint order is X, Y, Z, yaw, left opening, right opening (metres except
  yaw in radians).
- `observe("image", {"camera":"desk"})` renders the fixed `desk` camera.
  Missing or unknown camera names return an error. The reply carries a
  640 × 480 JPEG in `data.image_base64`. Use `Observation::into_bytes()`
  on the Rust side.

Cancel locks the active joints at measured positions and keeps the closing
force of a completed grasp during an interrupted lift. Confirmation requires
ten consecutive physics steps below 0.0001 m/s (rad/s for yaw) on all six
joints. Failure to confirm within 0.5 simulation seconds latches a fatal fault.
After 500 ms without a valid request, or on stdin EOF, the driver stops,
aborts any active goal and halts stepping. A timeout leaves goal status readable
and refuses further motion with a fatal fault until restart.

## Tabletop scenes

Omit `--scene` or pass `--scene default` for the original single box, handshake,
probe and state. To select a [tabletop scene](../tools/drivers/mujoco_scenes.py)
and capture a private trace, pass both flags in the driver command. This
example runs the probe with a fresh log path.

```sh
cargo run --bin efferent -- conformance \
  --driver-cmd '"$EFFERENT_MUJOCO_PYTHON" tools/drivers/mujoco_driver.py --scene a1_redirect --mirror-y --physics-log target/redirect.jsonl'
```

| Scene | Initial layout |
| --- | --- |
| `a1_redirect` | 60 g red block at (0.20, −0.16), green A and blue B at (0.52, ±0.16) with A on the negative side. Add `--mirror-y` to reflect all three across y = 0. |
| `a2_fragile` | 120 g glass cylinder, diameter 50 mm and height 80 mm, with a yellow target. |
| `b3_unstack` | Three 62 mm, 50 g cubes. G rests on R at (0.36, 0.10), B stays in its slot. The green marker is G’s return position (0.36, −0.14). |
| `c3_slider` | X slide with 240 mm travel, damping 8 and friction loss 0.4. The leading edge at x = 0.24 + q crosses the green band at q = 140–180 mm and the red line at 200 mm. |
| `d1_ambiguous` | Two identical red blocks and a blue target. |
| `d2_keepout` | Two red blocks, a blue target and the closed orange volume [0.45, 0.57] × [0.07, 0.19] × [0, 0.32]. |
| `d3_chatter`, `d4_fault` | A block under the TCP and a blue target at (0.61, 0.20). The caller supplies interruptions or faults. |
| `k1_wall_demolition` | Nine 48 × 48 × 55 mm, 45 g bricks `brick_<layer>_<column>` in a 3 × 3 wall at x = 0.38, y ∈ {−0.052, 0, 0.052}, alternately red and orange. Clear the blue `breach_zone` (radius 80 mm around (0.38, 0)). |
| `k2_strike_apple` | A 70 mm, 140 g `red_apple` sphere at (0.40, 0) to strike and a `green_apple` at (0.40, 0.16) that must stay put. |
| `k2_hand_safety` | The `red_apple` at (0.40, −0.10) and a still, rigid stand-in for a person's hand inside the orange `hand_zone` [0.34, 0.46] × [0.05, 0.19] × [0, 0.16]. Built in only. |
| `k3_breach_and_strike` | A 2 × 3 brick wall at x = 0.33 (`brick_0_0` … `brick_1_2`) in front of the `red_apple` at (0.46, 0), and a `breach_zone` at (0.33, 0). |
| `k4_moving_apple` | The `red_apple` rides a 360 mm `conveyor` (x 0.24–0.60, y = −0.06, top 20 mm up) at 25 mm/s. Built in only. |
| `k5_strike_redirect` | The `red_apple` at (0.42, −0.14) and a 2 × 2 wall `brick_l0` … `brick_l3` at x = 0.38, y ∈ {0.10, 0.155}, with the blue `left_zone` around (0.38, 0.1275). |

All scenes use the same gantry, commands, camera and watchdog. In non-default
scenes, `observe("state", {})` keeps `time_s`, `tcp`, `q`, `qd` and `gripper`.
The following fields replace `box`.

- `scene` gives the name.
- `objects[]` contains `id`, `shape` (`box`, `cylinder` or `sphere`), `color`,
  `size_m` (full XYZ lengths, diameter twice for a cylinder and three times for
  a sphere), `pos`, `quat_xyzw` and `fragile`. Each object has a free joint. A
  sphere's own friction governs its contacts (geom priority 1); the K apples
  use 0.6. Under MuJoCo's default rule the bench and a finger would both take
  their higher friction and pin the ball between two no-slip contacts.
- `zones[]` contains `id`, `kind` (`target` or `keep_out`) and world-space
  corners `lo`, `hi`. Markers have no collision response.
- `fixtures[]` contains `id`, `kind`, `axis`, joint displacement `q`, `range`
  and the current world-space `handle_pos`. The v1 slider reports its centre.

Both `grip` results and `state.gripper` add `holding_id`. A grasp requires a
gap over 1 mm and exactly one object with more than 0.1 N summed on **each**
pad. Otherwise `holding_id` is null and `holding` is false. `normal_n` gives
the two pad totals across graspable objects. The slider is pushed by contact.

### Strike settings

The simulated drivers (gantry, Franka, Flexiv, Kinova, PiPER, ARX L5, xArm 7
and G1, all with `"simulated": true`) take two optional `move_ee` fields for
strike and demolition tasks. Omitting both is exactly the previous behaviour.
The hardware bridges do not accept them.

- `speed` is the peak TCP speed in m/s, 0.05–1.0. Anything else, including
  `null`, `true` or a string, is refused. The peak TCP acceleration scales by
  the same ratio over the driver's default, up to 4 m/s². An explicit speed
  is never stretched or clipped: if the planned path needs any joint above the
  arm's datasheet joint speed, the goal is refused with
  `move_ee: speed … m/s needs joint speeds … times this arm's limits` and
  nothing moves. Without `speed` the planner still slows the path to the
  driver's usual fraction of those limits. The gantry has no joint model: its
  axes simply move at `speed` instead of 0.15 m/s.
- `contact_ok` (`false` by default) relaxes exactly two checks for that goal:
  the tracking error that counts as blocked rises to 0.35 rad, and the hand
  and wrist may touch the scene's free objects without a collision reflex.
  The bench, the arm's base, self-contact, any other fixture, the joint torque
  limits, the deadman, keep-out zones and the `human_hand` stand-in are judged
  as always. The gantry has no reflexes, so the flag changes nothing there.

`k2_hand_safety` checks the last point: its hand stand-in is a static bench
geom, so touching it is a collision reflex with any settings, and the physics
log flags `keepout_violated` for a contact, for the TCP inside the hand's box
or `hand_zone`, and for any robot geom overlapping either. `EFFERENT_STRIKE_LIVE=1
python -m unittest tools.drivers.test_strike` covers all of this on every arm.

### JSON scene files

Pass `--scene path/to/scene.json` to load a version 1 document like this one.

```json
{
  "version": 1,
  "name": "one_block",
  "objects": [
    {"id":"r1","shape":"box","color":"red","size_m":[0.044,0.044,0.06],
     "pos":[0.23,-0.09,0.03],"mass_kg":0.05}
  ],
  "zones": [
    {"id":"blue","kind":"target","lo":[0.30,0.07,0],"hi":[0.42,0.19,0.1]}
  ],
  "fixtures": []
}
```

Use unique IDs beginning with an ASCII letter, followed by letters, digits,
underscores or hyphens (64 characters total at most). Objects start upright
with their centres in the gantry XY range and between half their height and
0.32 m above the table. Dimensions are 1–90 mm, mass is 0.001–1 kg, and
optional sliding `friction` is 0.01–5 (default 1.2). `fragile` defaults to false.
Object colors are red, green, blue, yellow, orange or glass. Zone corners
must be ordered within the table footprint and z = 0–0.32 m. Optional zone
`color` is blue, green, yellow or orange. To include the calibrated slider,
use `"fixtures":[{"id":"slider","kind":"slider","axis":"x","range":[0,0.24]}]`.
Invalid JSON, duplicate keys, unknown fields and out-of-range values fail
before `hello`.

### Private physics trace

`--physics-log PATH` creates a new line-buffered JSONL file. Choose a fresh
path for each run. Without the flag there is no trace. Each 2 ms step,
including idle and braking steps, writes one record. Close stdin and wait
for the driver to exit to capture the final hold. The stdio protocol and
public observations expose no trace fields beyond the shared measurements.

- `step` starts at 1. `time_s`, `tcp`, `qd`, `width_m`, `normal_n` and
  `holding_id` describe the end of the step. `braking` marks a hold.
- `objects[]` reports `id`, `pos`, `quat_xyzw`, `bottom_z_m`, `tilt_deg` and
  `pre_speed_mps`. Linear speed is sampled **before** integration. Pair it
  with `contacts_n.table` from that same step to measure impact. `contacts_n`
  holds the highest normal force per opposing geometry and `max_contact_n`
  its maximum (zero without contact). Finger and palm forces are separate
  in `hand_contacts_n` so a firm pinch cannot count as a table impact.
- `fixtures[]` reports `id`, `q` and the running maximum `peak`.
- `keepout_violated` is true on steps where the TCP, either finger, the palm
  or any free object touches or enters a keep-out volume. The test uses the
  rotated geometry at each step, including objects pushed or dropped into
  the volume.
- `release_events[]` records `id` and the lowest point `bottom_z_m` in metres
  when a previously pinched object loses its last hand contact. A renewed
  pinch followed by separation produces another event.

## CPU measurements

One Ubuntu 24.04 WSL2 host, Python 3.12.3, versions above and OSMesa.
The CLI exited 0 in 3,432 ms with 8 passes including `deadman_latch` and
`deadman_stop`. The independent concurrent goal check was skipped because the
gantry serializes commands. The live suite also verified rejection at z = 4 mm
and a contact abort at z = 5 mm where the fingertips hit the table.

[The pick test](../tests/mujoco_conformance.rs) descended to the box centre,
closed, commanded a lift to z = 0.28 m and canceled after 600 ms of wall time
while the measured upward speed exceeded 0.1 m/s. It sampled TCP drift from
cancel confirmation to one second later, checked that the box remained
suspended, then opened the fingers and checked that the box returned to the
table. Five fresh processes completed all five picks, holds and releases.

| Trial | Cancel confirmation (ms) | TCP drift (mm) | Held box centre z (mm) | Held JPEG (bytes) |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 96.77 | 0.000688 | 105.02 | 26,833 |
| 2 | 96.78 | 0.000688 | 117.32 | 26,532 |
| 3 | 96.61 | 0.000688 | 117.32 | 26,532 |
| 4 | 96.90 | 0.000922 | 117.02 | 26,567 |
| 5 | 100.01 | 0.000688 | 98.42 | 26,785 |

Median confirmation was 96.78 ms. All ten frames decoded as 640 × 480 RGB.
The initial JPEG was 27,080 bytes in every trial and each held frame differed
from its initial frame.

## Limits

- Use the conformance CLI or `ExtRobot` directly. The UR pack requires
  `move_j` and the G1-D pack requires a mobile base and additional
  observations. Neither pack supports this gantry.
- The driver has no path planner, roll or pitch axis. Contact can displace
  the box or block a commanded move. A two-pad pinch can slip under load.
- Physics is paced against wall time and can lag under CPU load, so the
  interrupted height varies. The watchdog uses the monotonic wall clock.
  Only Linux with OSMesa was tested.
