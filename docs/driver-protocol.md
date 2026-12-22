# External Driver Protocol (stdio JSONL, v1)

This document specifies the line-delimited JSON protocol between Efferent (`--robot ext --driver-cmd '<command>'`) and an external robot driver process. It lets non-Rust drivers (Python SDKs, vendor simulators such as URSim, or bridges) implement the same goal, cancellation, hold and lockout invariants as built-in drivers, without opening a network socket.

## 1. Transport and framing

- The runtime launches the driver with `sh -c <driver-cmd>` with piped `stdin` and `stdout`.
- Every message on `stdin` (runtime → driver) and `stdout` (driver → runtime) is one UTF-8 JSON object terminated by a single `\n` (newline-delimited JSON / JSONL).
- `stderr` is reserved for human-readable diagnostics and is never parsed by the runtime.
- The driver must flush `stdout` after every line and must never print non-JSON text to `stdout`.

## 2. Startup handshake (`hello`)

Immediately after startup, before reading `stdin`, the driver writes one `hello` line to `stdout`:

```json
{
  "op": "hello",
  "version": 1,
  "driver": "ur-rtde",
  "robot": "ur-e-series",
  "deadman_ms": 1000,
  "capabilities": {
    "commands": [
      {"name": "move_ee", "resumable": true}
    ],
    "observations": ["state"],
    "probe": {
      "start": {
        "command": "move_ee",
        "args": {"pos": [-0.25, -0.43, 0.22], "quat_xyzw": [0.0, 1.0, 0.0, 0.0]}
      },
      "conflict": null,
      "independent": null,
      "brakes": false,
      "hold_pos": "/tcp/pos"
    }
  }
}
```

| Field | Type | Required | Meaning |
|---|---|---|---|
| `op` | string | yes | Must be `"hello"`. |
| `version` | integer | yes | Protocol version. Must be `1`; the runtime refuses any other version. |
| `driver` | string | yes | Short driver name (for logs and error messages). |
| `robot` | string | no | Target robot or simulator identifier. |
| `deadman_ms` | integer | yes | Deadman timeout in milliseconds (`100..=10000`). The runtime sends `alive` heartbeats at `deadman_ms / 2`. |
| `capabilities` | object | yes | Driver capability declaration: `commands` (`[{name, resumable, result_key?}]`), `observations` (array of observation names), optional `probe` (`{start, conflict?, independent?, brakes?, hold_pos?}`) for conformance testing, and optional `recover` (boolean, default `false`): whether the driver serves the `recover` op. |
| `capabilities.simulated` | boolean | no | Set to `true` only for a simulator. Defaults to `false`. |
| `capabilities.workspace` | object | no | Cartesian projection bounds in metres and arm count for [Universal](universal-bench.md) and [Room Tidy](room-tidy-bench.md). |
| `capabilities.impact` | boolean | no | `move_ee` accepts `speed` (m/s) and `contact_ok`. Defaults to `false`. |
| `capabilities.drawer` | boolean | no | The two-arm simulator supports hinged drawer fixtures. Defaults to `false`. |
| `capabilities.force_control` | boolean | no | `move_ee` accepts optional `stop_on_contact_n` (N) and `grip` accepts optional `width_m` (m) and `max_force_n` (N). Defaults to `false`. |

A workspace has `arms` equal to 1 or 2 and finite increasing pairs `x`, `y`, `z`. Only two-arm devices may specify `left_x`, `right_x`, `left_y` or `right_y`. Each optional pair must be finite, strictly increasing and contained in the corresponding `x` or `y` interval. Each omitted bound inherits its full axis interval. Both arms share `z`. For example, a simulator can report the following fields inside `capabilities`.

```json
{
  "workspace": {
    "x": [0.1, 0.5], "y": [-0.3, 0.3], "z": [0.02, 0.3], "arms": 2,
    "left_y": [-0.1, 0.3], "right_y": [-0.3, 0.1]
  },
  "impact": true
}
```

The profile describes layout projection and the model's workspace. The universal planner rejects every commanded waypoint outside this region. A finite TCP position above the ceiling is allowed only at the start of that arm’s first segment. It must start within the arm’s XY bounds and descend into the region with less than `1e-6` m of change on each horizontal axis. A profile never grants motion authority or relaxes driver safety boxes, joint or torque limits, collision checks, approvals or runtime checks. Legacy drivers can omit these fields. The universal pack requires an explicit workspace and `simulated: true`.

`efferent-eval --robot ext` requires an explicit `"simulated": true` in `hello.capabilities` before issuing commands, including homing. The evaluator relies on the driver's declaration. Omit the field or set it to `false` for hardware or an unknown target.

If the driver exits before sending `hello`, sends invalid JSON, or fails to send `hello` within the startup timeout, the runtime refuses to start.

## 3. Request, response and error format

Every request from the runtime carries a monotonically increasing positive integer `id` (`u64`) and an `op` string:

```json
{"id": 7, "op": "alive"}
```

Every response to a valid request echoes the exact same `id`:

- **Success:** `{"id": 7, "ok": true}` (no `"error"` field; fields depend on `op`).
- **Application error:** `{"id": 7, "error": "<short human message>"}`. The connection stays open and later requests continue normally.
- **Fault (optional):** An error reply may add `"fault": "recoverable"` or `"fault": "fatal"` when the device is stopped by a fault, for example `{"id": 7, "error": "protective stop", "fault": "recoverable"}`. The runtime reads it from `alive` and `recover` replies (it always asks `alive` after a failed command). Any other non-null value counts as `"fatal"`. An error without `fault` keeps its v1 meaning, so drivers that never send it work unchanged.

### Faults

| `fault` | Meaning | Examples | What the runtime does |
|---|---|---|---|
| `"recoverable"` | The controller stopped the device and holds it; it can be cleared remotely once a person approved it. | UR protective stop. | Aborts the job, sends nothing more except the cancel of the job's own goal, and locks out all motion. Only the `recover` control tool lifts the lock: the person approves it on the terminal (never waived by `--no-approval`), the driver's `recover` succeeds and the next `alive` succeeds. If the goal's cancel was not confirmed, `recover` is refused for the rest of the session. |
| `"fatal"` | A person must deal with the device at the device. | Emergency stop, safeguard stop, safety violation or fault, power off, lost link to the controller, deadman trip. | Aborts the job, sends nothing more (not even a cancel) and locks out all motion for the rest of the session. |

### Cancellation safety and torn writes

The runtime may drop an in-flight request future (for example when a human interrupt cancels a waiting step).

1. **Late replies:** Because every request has a unique monotonic `id`, the runtime discards any reply with `id < expected_id` and never confuses a late reply with the current request's answer.
2. **Torn writes:** If a request is dropped mid-write, the runtime writes a single `\n` before its next request to close the partial line. When the driver reads a line that is not valid JSON (or has no integer `id`), it **must** reply with an error object **without** an `id` field and continue reading the next line:

   ```json
   {"error": "invalid json"}
   ```

   The runtime expects and discards one id-less error per torn write.
3. **Protocol violation / process death:** Invalid JSON on `stdout`, an answer with an unexpected `id` (`id > expected_id` or missing `id` with no pending torn write), `EOF` on `stdout`, a broken pipe, a request timeout, or child process exit are all treated as **robot lost**: the runtime closes the pipe and fails closed on every subsequent call. `alive` then reports a fatal fault.

## 4. Operations (v1)

Unsupported commands or observations (for example `grip` or `drive` on a bare industrial arm) must return `{"id": <id>, "error": "unsupported ..."}`.

### `alive`

Liveness check and heartbeat. Also resets the driver's deadman timer.

- Request: `{"id": 1, "op": "alive"}`
- Reply: `{"id": 1, "ok": true}` only when the device can take motions; otherwise `{"id": 1, "error": "...", "fault": "..."}` (`fault` optional, see [Faults](#faults)).

### `start`

Start an asynchronous command declared in `capabilities.commands`. Must return an opaque goal ID promptly without waiting for arrival, and must fail closed on undeclared commands or invalid `args`.

- Request: `{"id": 2, "op": "start", "command": "move_ee", "args": {"pos": [-0.25, -0.43, 0.22], "quat_xyzw": [0.0, 1.0, 0.0, 0.0]}}`
- Reply: `{"id": 2, "goal_id": "<opaque string>"}` or `{"id": 2, "error": "..."}`

#### Room Tidy

**Simulation only, never tested on or run on physical hardware.** The
[Room Tidy pack](room-tidy-bench.md) requires an explicit
`capabilities.simulated: true`, `drawer: true`, a two-arm workspace and
`state`. Presence of `drive` in `capabilities.commands` identifies the
mobile base. Station poses come from state. The pack uses `move_ee` with
world-frame `pos` and optional `quat_xyzw`, and `grip` with `action` set
to `open` or `close`. Both take `arm` set to `left` or `right`. Validate
world targets in the live body frame against each arm's workspace.
Advertise `recover: true` for the fault scenario.

* Declare `{"name":"drive","resumable":false,"result_key":"base"}`.
  Accept finite `forward_m` and `turn_rad` with absolute limits of 0.5 m
  and π/2 radians (angular tolerance 1e-9). Turn before translating.
  The driver independently enforces these limits and caps linear and
  angular speeds at 0.1 m/s and 0.3 rad/s. A collision with furniture or
  an object triggers a recoverable protective stop. Base and arm or
  gripper motions are mutually exclusive in both directions. Report the
  actual simulator pose in `result.base`. Abort with a recoverable stop
  if the final XY or wrapped yaw error exceeds 0.02 m or 0.02 rad.
* Drivers with a lift declare
  `{"name":"set_torso","resumable":true,"result_key":"torso"}`.
  Accept a finite absolute `height_m` within the range in `state.torso`
  and independently enforce a speed limit of 0.05 m/s. Return the measured
  torso state in `result.torso`. Reissuing the same target is idempotent.
  Lift motion is explicit and mutually exclusive with `drive`, `move_ee`,
  `move_j`, `grip` and `look_head` in both directions. Apply the same
  cancel, hold and deadman rules. Contact with a fixture or an obstacle
  during descent requires a recoverable protective stop.
* Protocol v1 optionally supports
  `{"name":"look_head","resumable":true,"result_key":"head"}`.
  Room Tidy requires this command. Both arguments must be finite, with
  `yaw_rad` in [-1.0, 1.0] and `pitch_rad` in [-0.8, 0.35]. Return both
  angles in the goal's `result.head`. The same cancellation, hold and
  deadman requirements cover the base and head.
* Drivers that declare `capabilities.force_control: true` accept optional
  force-control parameters on `move_ee` and `grip` and declare
  `result_key: "move_ee"` on `move_ee`. Out-of-range or non-finite values
  fail closed without clamping.
  - `move_ee.stop_on_contact_n` (optional finite number in `(0, 30]` N,
    strictly below the wrist torque reflex): runs a guarded move with peak
    TCP speed capped at `GUARDED_EE_SPEED` (`0.015 m/s`), monitoring the
    total normal contact force between the assembly of (active arm's palm
    and finger geoms + the object/handle currently held by that arm) and
    external geoms outside the robot and held object (internal pinch force
    between fingers and the held object is excluded). When reached, the
    driver stops advancing and calls the existing confirmed `hold()`.
    Every `move_ee` on a `force_control` driver returns
    `result: {"stopped_on_contact": <bool>, "contact_n": <peak external N during stop/hold>}`
    on `status: "succeeded"`. Guarded moves never exempt hand contact with
    static furniture; collision reflexes and unconfirmed-hold protections
    retain their existing fatal/protective semantics.
  - `grip.width_m` (optional finite number in `[0, 0.08]` m) commands the
    parallel fingers to that total opening; `grip.max_force_n` (optional
    finite number in `(0, 40]` N) limits gripper pinch force via servo
    setpoint clamping (`ctrl >= q - F/k` without mutating model limits),
    leaving subsequent default `grip` commands unaffected. Results reuse
    the existing `state.gripper` fields (`width_m`, `normal_n`, `holding`,
    etc.).

```jsonl
{"id":9,"op":"start","command":"look_head","args":{"yaw_rad":0.2,"pitch_rad":-0.4}}
{"id":10,"op":"start","command":"set_torso","args":{"height_m":0.0}}
```

### `goal`

Query the status of a goal by ID.

- Request: `{"id": 3, "op": "goal", "goal_id": "<id>", "wait_ms": 0}`
- Reply:
  ```json
  {
    "id": 3,
    "status": "executing",
    "message": "",
    "pos_err_mm": 42.1,
    "result": null
  }
  ```
- Valid `status` values:
  - Non-final: `"accepted"`, `"executing"`
  - Final: `"succeeded"`, `"canceled"`, `"aborted"`, `"preempted"`
- `message` (optional string, default `""`), `pos_err_mm` (optional JSON number or per-actuator map, default `null`), `result` (optional JSON value, default `null`).
- **Fail closed:** An unknown or unreadable `goal_id` must return `{"id": 3, "error": "unknown goal ..."}`.
- The runtime polls with `wait_ms: 0` so `cancel` and `alive` heartbeats are never blocked behind a long poll on the shared stdio pipe.

### `cancel`

Stop one specific goal and hold the affected actuator where it is.

- Request: `{"id": 4, "op": "cancel", "goal_id": "<id>"}`
- Reply: `{"id": 4, "status": "canceled"}` (or the goal's already-final status) or `{"id": 4, "error": "..."}`
- **Confirmed hold rule:** The driver **must not** return a success reply until the device has confirmed that the motion is stopped/holding (or braking to zero velocity). If confirmation fails, times out, or the state is ambiguous, the driver must return `{"id": 4, "error": "..."}` so the runtime locks out new motions until confirmed.
- **ID isolation:** Cancelling `goal_id` must only affect that goal and must never cancel or disturb another running goal.
- **Unknown ID:** Must return `{"id": 4, "error": "unknown goal ..."}`.

### `observe`

Read-only observation query (e.g. `state`, `find`).

- Request: `{"id": 5, "op": "observe", "what": "state", "args": {}}`
- Reply:
  ```json
  {
    "id": 5,
    "data": {
      "tcp": {"pos": [-0.40, -0.43, 0.22], "quat_xyzw": [0.0, 1.0, 0.0, 0.0]}
    }
  }
  ```
- For `what: "find"`, `args` is `{"query": "apple"}` and `data` is an array of `{"name": ..., "pos_base": [x, y, z]}` objects. Unsupported observations must return `{"id": 5, "error": "unsupported observation: ..."}`.

For `what: "image"`, pass `args: {"camera": "<name>"}` as with the built-in
backends. For example, [MuJoCo](mujoco.md) accepts `{"camera": "desk"}`.
A driver can return image bytes as a nonempty, standard padded Base64 string
in `data.image_base64`. `ExtRobot` decodes this payload into `Observation::Bytes`.
Image replies without that key and all other observations remain JSON.

#### Room Tidy state

`observe("state", {})` returns the following fields, with lengths in
metres, angles in radians and time in seconds.

| Field | Contents |
| --- | --- |
| `scene`, `time_s` | `room:<task_id>` and the simulation clock shared with the private physics log. |
| `base`, `head` | Simulator pose and speeds `{x,y,yaw,lin,ang}` and head angles `{yaw_rad,pitch_rad}`. |
| `torso` (optional) | `{height_m,min_m,max_m}` in metres. Required when `set_torso` is declared. |
| `furniture` (optional) | Static furniture only. Each `{id,footprint,z_lo,z_hi}` contains a convex polygon of world [x,y] vertices and vertical bounds. Exclude movable objects and the sliding drawer. |
| `left`, `right` | World-frame `tcp.{pos,quat_xyzw}` and `gripper.{open,holding,holding_id,width_m,normal_n}`. |
| `stations` | A map from `desk`, `shelf`, `coffee_table`, `trash_bin` and `center` to world `[x,y,yaw]` poses. |
| `zones` | Array of `{id,kind,lo,hi}` records with world XYZ corners. Kinds include `workzone`, `storage`, `trash`, `walkway` and `tray`. |
| `fixtures` | Array of `{id,kind,axis,q,open_q,closed_q,handle_pos,lo,hi}` records. The drawer interior and handle move with the slide. |
| `objects` | Array of `{id,category,fragile,color,pos,size_m}` records. Categories are `book`, `vessel`, `trash` and `ambiguous`. |

The arm workspace stays in body coordinates at the fully raised reference.
For each world target, undo the live base translation and yaw and subtract
`height_m - max_m` from world Z. Use a zero offset when `torso` is absent.
Keep `move_ee` targets in world coordinates.

The vision pack removes object records and masks gripper identities before
model feedback. Keep diagnostic strings free of private scene truth.
Advertise `image` and `camera_info` for vision and `depth` for pixel probes.
Use only `head`, `left_wrist` and `right_wrist`. Calibration follows the
camera and depth conventions below, in the world frame at the live base
and camera pose.

#### Universal camera calibration

Universal vision requires an external driver with `capabilities.simulated: true` and
`image` in `capabilities.observations`. It is untested on hardware. Return a JPEG
in `data.image_base64` without object annotations or private metadata. For each
successful image read the runtime also requests `camera_info` for the same camera
(`desk` by default, `overhead` or `studio`). A single arm also accepts `wrist`.
Two arms use `left_wrist` and `right_wrist`. Available views depend on the driver.
For a wrist view, `observe("camera_info", {"camera": "wrist"})` or its two-arm
equivalent must report live extrinsics at the current joint pose.
The runtime queries calibration directly even when only `state` and `image`
are advertised, as in the [MuJoCo profiles](perturb-sim.md).

```json
{"id":7,"op":"observe","what":"camera_info","args":{"camera":"overhead"}}
```

Example reply for a camera looking down the world Z axis

```json
{
  "id": 7,
  "data": {
    "camera": "overhead", "width": 640, "height": 480,
    "intrinsics": {"fx": 560, "fy": 560, "cx": 320, "cy": 240},
    "extrinsics": {
      "pos": [0.4, 0, 1.18],
      "rot_world_from_cam": [[1,0,0],[0,1,0],[0,0,1]]
    }
  }
}
```

Use the pinhole calibration of the returned frame. The origin is the upper left
image edge, with pixel centres at `(column + 0.5, row + 0.5)`. Hold moving
cameras still because each request takes a separate snapshot.
The camera origin `pos` is in world metres. The row-major rotation maps camera
axes (+X right, +Y up, −Z forward) to world axes. The ray for pixel `(u,v)` starts
at `pos` and has direction `rot_world_from_cam * [(u-cx)/fx, (cy-v)/fy, -1]`.
The runtime also accepts an undistorted single launcher view with `K`,
`pose_base.pos`, `pose_base.quat_xyzw`, `width`, `height` and `x_offset: 0` in
the same world frame. It converts the optical convention (+Y down, +Z forward)
by negating the last two rotation columns.

With RGB alone, use corresponding pixels from multiple viewpoints to
triangulate a point. A driver without calibration should return the usual
unsupported observation error. The model receives the JPEG with a calibration
unavailable notice if the calibration is missing or unusable.

#### Universal depth

Simulated RGB-D drivers advertise `"depth"` in `hello.capabilities.observations`,
for example `["state", "image", "depth"]`. The observation
`observe("depth", {"camera": cam})` returns JSON. The reply body below omits
the transport request ID, which the driver echoes as usual.

```json
{"data": {"camera": "<cam>", "width": 640, "height": 480, "encoding": "png16", "scale_m": 0.001, "depth_png_base64": "<base64>"}}
```

Echo the requested camera name and report the actual frame dimensions.
`depth_png_base64` encodes a single-channel unsigned 16-bit PNG in standard
Base64. A positive sample gives optical-axis depth `z = value * scale_m` in
metres. This is the perpendicular distance to the camera plane. Using range
along the pixel ray would give incorrect off-axis points. Zero means no reading,
including out-of-range samples and infrared dropout on transparent surfaces.

Depth aligns pixel for pixel with the same camera's RGB frame and shares its
`camera_info` intrinsics. For `probe_depth`, use the supplied zero-based integer
pixel indices `(u, v)` directly. With +X right, +Y up and −Z forward, compute

```text
X_c = (u - cx) * z / fx
Y_c = -(v - cy) * z / fy
Z_c = -z
world = extrinsics.pos + rot_world_from_cam * [X_c, Y_c, Z_c]
```

The [simulation profiles](universal-bench.md#perception) share one depth
encoder and noise model. These assumptions have no hardware calibration.

### `recover`

Clear a recoverable fault. Optional: the runtime sends it only to drivers whose `hello` declares `capabilities.recover: true`, and only after a person approved the recovery on the terminal. For any other driver, `recover` fails in the runtime without a request and the lock stays.

- Request: `{"id": 6, "op": "recover"}`
- Reply: `{"id": 6, "ok": true}` only after the controller has cleared the fault and can take motions again (or there was nothing to clear); otherwise `{"id": 6, "error": "...", "fault": "..."}`.
- A driver **must not** clear a fatal fault: it returns an error with `"fault": "fatal"`.
- `recover` moves nothing. The runtime checks `alive` afterwards; any new motion still needs its own call and approval.

## 5. Deadman switch and process-loss rules

The runtime cannot be trusted to stop the robot if the runtime itself hangs or crashes (`SIGKILL`). Safety therefore relies on a driver-side deadman timer:

1. In `hello`, the driver declares `deadman_ms` (e.g. `500` ms).
2. The runtime runs an independent heartbeat task on its own async runtime that sends `{"op": "alive"}` every `deadman_ms / 2`. If the runtime stalls, deadlocks, panics or is killed, heartbeats stop. An error reply (for example a recoverable fault while a person decides on `recover`) does not stop them; only a lost driver (rule 5) does.
3. The driver tracks the time since the last valid message received on `stdin`. If `deadman_ms` elapses with no incoming message:
   - The driver **must** immediately stop and hold all active motions on the device (the same physical stop/brake path used by `cancel`),
   - Mark any active goals `"aborted"` with reason `"deadman timeout"`, and
   - Latch into a deadman-tripped state so any later `alive`, `recover` or motion request returns an error (with `"fault": "fatal"`) until the driver is restarted.
4. If `stdin` reaches `EOF` (runtime exited or was killed), the driver **must** immediately stop and hold all active motions **before** exiting.
5. On the runtime side, process exit, `EOF`, broken pipe, or request timeout marks the driver as lost (`alive()` and every subsequent command return `Err`, and `alive()` reports a fatal fault), which causes `Runner` to abort, send no further commands, and lock out motions for the rest of the session.

## 6. Mutual exclusion

If a driver controls mutually exclusive resources (such as arms/grippers and a mobile base), it must reject conflicting starts while the conflicting resource is active or braking, returning `{"id": <id>, "error": "..."}`. Every driver must pass the generic driver conformance suite (`src/conformance.rs`) before driving real hardware.

## 7. Run conformance checks

Use a simulator first. **This command runs the driver's declared probe motions without
interactive approval and intentionally stops heartbeats.** It needs no model, pack or
API key. From the repository root, with `efferent` on `PATH`, run

```sh
efferent conformance --driver-cmd 'python3 tools/drivers/fake_arm.py'
efferent conformance --driver-cmd 'python3 tools/drivers/starter_python.py' --json

cargo build --locked --manifest-path tools/drivers/starter_rust/Cargo.toml
efferent conformance --driver-cmd 'tools/drivers/starter_rust/target/debug/starter-rust'
```

The default report lists `PASS`, `SKIP` or `FAIL` per check, reasons for skipped
or failed checks, and total elapsed time. `--json` writes one object with
`elapsed_ms` and a `checks` array of `{check, status, reason?}` to stdout.
The command exits 0 if every applicable check passes. A startup error or failed
check stops the run and exits 1. For example, add `--refuse-cancel` inside the
quoted `fake_arm.py` command to see a failure.

After startup and liveness checks, the command runs the generic driver suite.
Declare a safe, repeatable `probe.start` that stays active long enough for both
cancellation and a full `deadman_ms` interval. The final check starts that probe
again, stops sending requests for `deadman_ms` plus 100 ms of scheduling margin,
then checks two things.

- `deadman_latch` requires application errors on two consecutive `alive` requests. A timeout, malformed
  reply or process exit fails the check. This check runs even without a probe.
- `deadman_stop` checks that the active goal reports `aborted`. It is skipped
  when there is no probe or when the latched driver refuses all goal queries
  (as `fake_arm.py` does). A skip leaves the stop unverified. Protocol replies
  alone cannot establish physical stopping time or drift after a deadman trip.

`efferent run --robot ext --hardware-ack` runs a shorter pre-flight gate before
the first model turn ([architecture](architecture.md#pre-flight-gate)). It
requires `deadman_ms` of at most 1000 and an answered heartbeat, a probe with
`hold_pos`, and a confirmed cancel with no drift, but it never trips the
deadman: a tripped driver must be restarted. Run `efferent conformance` for the
deadman trip.

## 8. Start a driver

[Python](../tools/drivers/starter_python.py) uses only the standard library.
[Rust](../tools/drivers/starter_rust/src/main.rs) is a standalone crate with
`serde_json` as its only direct dependency. Both simulate one axis with a
two-second `move` to an absolute `x` in metres, report its position at `/pos`
in `state`, and keep goal status readable after a watchdog trip.

To adapt a starter, update the capabilities and probe, validate the device's
workspace before starting a motion, and replace interpolation with device
feedback. Use the same confirmed stop path for cancel, timeout and EOF.
Keep blocking SDK operations out of the watchdog's critical section so it can
stop motion even when a request stalls.
