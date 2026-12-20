# UFACTORY xArm 7 on a CPU

**MuJoCo simulation only; never run on physical hardware.** Never tested on
physical hardware. The [driver](../tools/drivers/xarm7_mujoco_driver.py) speaks
[stdio JSONL v1](driver-protocol.md) to Efferent. It has no controller transport
or vendor SDK dependency. All limits and stop measurements below describe the
simulation.

## Setup

Use the existing [CPU MuJoCo environment](mujoco.md#run-on-a-cpu) with NumPy,
Pillow and offscreen GL. From the repository root, run

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
"$EFFERENT_MUJOCO_PYTHON" tools/drivers/fetch_xarm7_assets.py
for scene in default keepout; do
  efferent conformance --driver-cmd \
    "$EFFERENT_MUJOCO_PYTHON tools/drivers/xarm7_mujoco_driver.py --scene $scene"
done
```

The [fetcher](../tools/drivers/fetch_xarm7_assets.py) pins the complete
[Menagerie ufactory_xarm7 directory](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/ufactory_xarm7)
at `c78175e250ba36b0c131b8886bdce64eb77bb22a`. Its
[model-specific LICENSE](https://github.com/google-deepmind/mujoco_menagerie/blob/c78175e250ba36b0c131b8886bdce64eb77bb22a/ufactory_xarm7/LICENSE)
is **BSD-3-Clause**, copyright (c) 2018, UFACTORY Inc. The
[model notes](https://github.com/google-deepmind/mujoco_menagerie/blob/c78175e250ba36b0c131b8886bdce64eb77bb22a/ufactory_xarm7/README.md)
trace the MJCF to UFACTORY's xarm_ros URDF.

The cache at `~/.local/share/efferent-mujoco/menagerie/ufactory_xarm7` contains
24 unmodified upstream files (6,260,600 bytes including LICENSE) plus a generated
`SOURCE.txt` (314 bytes). The largest file is `xarm7.png` (1,692,813 bytes).
Set `EFFERENT_XARM7_ASSETS` to override the directory for both tools. The fetcher
verifies SHA-256 before replacement and reuses matching files. Startup checks
every pinned file again and fails closed offline on any mismatch. Only the
fetcher needs network access.

## Bench and protocol

`hello` advertises `mujoco-xarm7`, robot `ufactory-xarm7`, `simulated: true`,
`recover: true`, `deadman_ms: 500` and `probe.hold_pos: /tcp/pos`. One goal may run
at a time. Both motion commands are resumable. A gripper command returns its
measurement under the `gripper` result key and cannot resume.

| Command | Example args | Simulation behavior |
| --- | --- | --- |
| `move_ee` | `{"pos":[0.36,0,0.01],"quat_xyzw":[0,0,0,1]}` | Straight Cartesian path in metres. Omitting the quaternion retains the tool orientation. The parallel hand admits a half-turn about tool z. |
| `move_j` | `{"q":[-0.30,-0.02498,0,1.05756,0,1.08253,0]}` | Seven absolute joint angles in radians, ordered joint1 through joint7. |
| `grip` | `{"action":"close"}` or `{"action":"open"}` | The split tendon drives two articulated fingers. Opposing pad forces on the same object establish a grasp. |

`state` exposes time, TCP pose, gripper width and normal forces, and 13 values
each for `q` and `qd` (arm, then left and right driver, follower and inner
knuckle angles and rates). The `image` cameras `desk` and `studio` return
640×480 JPEGs. The tabletop is z = 0, the base is at (−0.10, 0, 0) m and
the home TCP is (0.36, 0, 0.20) m. The native `link_tcp` origin stays 172 mm
along the hand axis. Its frame is rotated by π about local y so identity points
the gripper down.

- **default** places a free 50 g box below the open hand. Try the Cartesian
  example, close, then lift to `[0.36,0,0.18]`. Contact and friction carry the box.
- **keepout** adds an elevated orange zone from `[0.08,-0.21,0.47]` to
  `[0.19,-0.15,0.62]`. From home the joint example sweeps link5 into it with
  the TCP and hand clear. Changing joint1 to +0.30 gives a clear control.
  This is a detection zone. It reports `keepout_violated` in state and in
  each optional `--physics-log NEW_FILE` sample, including braking. The test
  covers the TCP, the free object and all 17 robot collision geoms (base,
  seven links, palm, four knuckles and four pads). The marker exerts no force.

## Planning and stopping

The scene edits the native `xarm7.xml` in memory. Gravity compensation, zero
dry friction and zero return spring stiffness reduce static tracking error.
The pads swing down as the four-bar linkage closes. To reduce the impulse
transmitted through a resting object to the table, the driver, follower and
inner knuckle joints use 0.0005 kg·m² of armature each. Both pad classes use
`solref=".010 1"`. The tendon servo retains gains 100 and 3 and targets
0 and 0.84 rad. Its ±1 N·m limit bounds sustained squeeze after contact.
The armature, pad response and tendon limit are simulation tuning, not
system-identified on hardware.

The shared tabletop planner uses minimum-jerk timing and damped least squares
IK with a null-space pull toward home. Cartesian targets must fit x 0.08–0.64,
y −0.24–0.24 and z 0.005–0.32 m. The joint planner uses 0.8 rad/s and
3 rad/s². Both paths check joint margins (0.01 rad), Jacobian singular values
(minimum 0.02), TCP height and moving geometry against the tabletop at samples
at most 20 ms apart. These are discrete checks. During motion, unexpected
contact, excessive tracking error or failure to settle triggers a protective stop.

Cancel, deadman, EOF, protective stops and physics faults use one `hold()`.
It brakes from measured velocity, latches the arm servos and arrests any active
gripper command at the measured tendon length. A lift retains grip force.
Confirmation requires ten consecutive 2 ms steps with every robot joint below
0.0001 rad/s and TCP linear and angular speed below 0.0001 m/s and 0.0001 rad/s.
A stopped goal gets `confirmed: true` only then. Failure to confirm within
one simulated second or an exception latches `fatal`. A confirmed protective
stop permits `recover` after another successful hold. Deadman, EOF and physics
faults require restarting the simulation.

## Official SDK comparison

This table compares intent with the TCP controller API in
[xArm-Developer/xArm-Python-SDK at 2b49c21](https://github.com/xArm-Developer/xArm-Python-SDK/blob/2b49c2180b885971badeed6f0f24675033eeac7c/xarm/wrapper/xarm_api.py).
There is no hardware adapter or safety certification.

| Efferent operation | SDK counterpart | Important difference |
| --- | --- | --- |
| `move_j` | `set_servo_angle` | All seven angles correspond to the SDK list form with `is_radian=True`. SDK submission with `wait=False` does not establish arrival. |
| `move_ee` | `set_position` | SDK translation uses mm and orientation uses roll, pitch and yaw. Tool and base frames would need calibration. |
| `grip` | `set_gripper_position` | Vendor position units depend on the gripper. Simulated pad gap and forces come from MuJoCo. |
| Cancel and confirmed hold | `set_state` | SDK state 3 is pause, 4 is stop, 6 is deceleration stop and 0 is motion. These controller states give no per-goal velocity confirmation. |
| Deadman or fatal stop | `emergency_stop()` | The pinned [implementation](https://github.com/xArm-Developer/xArm-Python-SDK/blob/2b49c2180b885971badeed6f0f24675033eeac7c/xarm/x3/xarm.py#L1109-L1119) requests state 4 and retries for up to 3 s before synchronizing. Despite the wrapper comment, this method contains no automatic re-enable or error clear. A software call cannot substitute for a physical emergency stop. |
| Recoverable fault | `clean_error()` | The SDK separates error clearing, motion enable and motion state. Simulation recovery rechecks stillness and never clears a fatal latch or resumes the old goal. |

## Verification

```sh
"$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_xarm7_driver
EFFERENT_XARM7_LIVE=1 "$EFFERENT_MUJOCO_PYTHON" -m unittest tools.drivers.test_xarm7_driver
cargo +stable test --test xarm7_conformance -- --ignored --nocapture
```

On CPU MuJoCo 4.2.0 with OSMesa both scenes passed eight CLI checks each.
Only `cancel_by_id_does_not_affect_other_goals` skipped because there is no
independent concurrent goal. The Rust drift test starts five moves alternating
y = ±0.18 m at x = 0.36, z = 0.20 in `default`. It cancels after 500 ms,
times the reply on the host clock, then compares the measured TCP positions
immediately after confirmation and one wall-clock second later.

| Trial | Cancel to confirmation (ms) | TCP drift after 1 s (mm) |
| --- | ---: | ---: |
| 1 | 274.59 | 0.00330920 |
| 2 | 264.56 | 0.00324535 |
| 3 | 278.51 | 0.00329941 |
| 4 | 262.58 | 0.00326222 |
| 5 | 288.55 | 0.00331642 |

## Strike settings

`move_ee` takes the optional `speed` and `contact_ok` described in
[mujoco.md](mujoco.md#strike-settings); without them nothing changes. An
explicit speed may use the datasheet joint speed of 180°/s (π rad/s), never
more; the default planner keeps 0.8 rad/s. With `contact_ok` a joint counts as
blocked only beyond 0.35 rad of tracking error and link 6, link 7, the gripper
and its finger linkages may touch the scene's free objects. The bench and base
reflex, self-contact, the deadman and keep-outs are unchanged.

Measured with `EFFERENT_STRIKE_LIVE=1 python -m unittest
tools.drivers.test_strike` (CPU MuJoCo 4.2.0, simulated time):

- Fastest legal probe: 1.0 m/s to [0.36, 0.18, 0.20], cancelled halfway at 0.69
  m/s. The hold confirmed after 370 ms; braking distance 54.7 mm.
- `keepout`: fingers closed, x 0.22 → 0.48 at z = 0.035 and 0.8 m/s knocked
  `part` 0.37 m (peak 62.9 N). Without `contact_ok` the same strike stops as
  `tracking error`.
