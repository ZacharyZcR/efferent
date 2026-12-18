# MuJoCo tabletop driver

[The driver](../tools/drivers/mujoco_driver.py) runs an embedded MJCF scene over
[stdio JSONL v1](driver-protocol.md). A Cartesian gantry with a yaw wrist and two
parallel fingers starts above a 50 g box. The box has a free joint. Only contact
and friction carry it during a lift. Gravity is 9.81 m/s² and the physics step
is 2 ms.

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

- This is a single simulation scene. Use the conformance CLI or `ExtRobot`
  directly. The UR pack requires `move_j` and the G1-D pack requires a mobile
  base and additional observations. Neither pack supports this gantry.
- The driver has no path planner, roll or pitch axis. Contact can displace
  the box or block a commanded move. A two-pad pinch can slip under load.
- Physics is paced against wall time and can lag under CPU load, so the
  interrupted height varies. The watchdog uses the monotonic wall clock.
  Only Linux with OSMesa was tested.
