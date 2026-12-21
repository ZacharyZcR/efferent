# Architecture

Efferent aims to be a minimal agent runner for physical systems that is not tied to one model or one robot: the agent loop and interrupt/steer workflow of a coding agent, paired with the deterministic execution, cancellation, hold and approval guarantees required when commands move physical hardware.

Simulation is meant to be a **first-class backend** on the same contract as real hardware and industrial SDKs: the same session, runner, skills, approval checks and interruption evaluation (`efferent-eval`) should run against a simulator or a real backend by changing configuration. Today only simulators have run—Unitree G1-D (Isaac Sim, Unitree DDS, built-in simulator) Universal Robots e-Series (URSim and a simplified single-arm model in the built-in simulator), a single-gripper tabletop gantry, a 7-axis Franka Emika Panda, a standing 29-DOF Unitree G1 (arms only), UFACTORY xArm 7, AgileX PiPER, ARX L5, ALOHA 2, Flexiv Rizon 4 and Kinova Gen3 (MuJoCo on the CPU, no vendor SDK, not tested on hardware), a single-arm Franka Emika Panda for the Universal tasks on Isaac Sim 6.2, and mocks of the SO-101 arm and a LeRobot `Robot` adapter with no serial port code—and Efferent has not run on real hardware. This simulation and evaluation side is **RUA Sim**.

> **Design rule:** Abstractions follow the second real user, never imagined hardware. Every section below marks what is **Implemented** today (`v0.13`) versus **Planned**.

---

## 1. Layers

```text
Person (text / offline speech)
        │
        ▼
  ┌───────────┐     ┌───────────────────────────────────────────────┐
  │  Model    │ ◀─▶ │  Session (turns, batch validation, approval)  │
  └───────────┘     └───────────────────────┬───────────────────────┘
                                            │ validated Plan (from Pack)
                                            ▼
                    ┌───────────────────────────────────────────────┐
                    │  Runner (preemption, cancel-by-id, hold,      │
                    │          blocked lock, pause/resume, audit)   │
                    └───────────────────────┬───────────────────────┘
                                            │ Driver contract (goal protocol)
        ┌─────────────────┬─────────────────┼─────────────────┬───────────────────┐
        ▼                 ▼                 ▼                 ▼                   ▼
  Built-in sim      Isaac launcher     Unitree DDS     External drivers     Native industrial
  (deterministic)   (HTTP loopback)    (rt/lowcmd)     (stdio JSONL, e.g.   SDKs (Rust FFI,
  [Implemented]     [Implemented]      [Implemented]    URSim)               OPC UA / PLC)
                                                       [Implemented]        [Planned]
```

| Layer | Responsibility | Status |
| --- | --- | --- |
| **Model** (`src/model.rs`) | Turns conversation + tool schema into one assistant reply; dropping the future abandons the turn. Two drivers: OpenAI-compatible chat completions (`Chat`) and the Anthropic Messages API (`Messages`, which converts the conversation at the wire and keeps each reply's content blocks so thinking blocks go back unchanged); `--provider` picks one. The realtime speech models (`src/realtime/`, `--provider openai-realtime` or `gemini-live`, [realtime.md](realtime.md)) are not a `Model`: one barge-in loop runs over the WebSocket, with a Sans-IO `Wire` per provider that only translates messages, and their tool calls go through the session's batch validation, approval and runner (`session::run_call`). The loop cancels the robot's own voice from the microphone at 24 kHz with the pure-Rust echo canceller in `src/aec.rs` and accepts simulator-only `--listen steer`; tested only against loopback mocks and synthetic audio. VLA drivers are future additions; no placeholder shape is reserved in the trait. | Implemented (chat; realtime on a mock only) / Planned (VLA) |
| **Session** (`src/session.rs`, `src/approval.rs`) | Full-duplex loop over person input, model turns and runner events; parses and validates an entire tool batch before running any call; gates every motion behind `/dev/tty` approval unless `--no-approval` is set. `--listen stop` (default) or simulator-only `--listen steer` decides whether speech stops motion ([below](#listening-during-motion)). `efferent serve` (`src/serve/`, [serve-protocol.md](serve-protocol.md)) puts one trusted controller above the same Session over stdio NDJSON or an authenticated loopback WebSocket; only on simulators can `--approval host` let it answer approvals. A local reflex (`Heard::Reflex`, raised by the tabletop grasp watch) stops motion in either listen mode ([below](#local-reflex-stops)). | Implemented (serve, steer and the reflex on simulators only) |
| **Pack** (`src/pack/`) | Robot- and task-specific tool schemas, system prompt, workspace bounds, skill recipes and eval scenarios. Eight packs: the G1-D supermarket reference pack (`src/pack/g1d_supermarket`, `--pack g1d`, default), a single-arm UR e-Series pack (`src/pack/ur_arm`, `--pack ur`), a single-gripper tabletop gantry pack for the Tabletop Benchmark (`src/pack/tabletop`, `--pack tabletop`), the G1-D drawer pack (`src/pack/g1d_drawer`, `--pack g1d-drawer`, built-in simulator only), the two-arm Unitree G1 pack (`src/pack/g1_bimanual`, `--pack g1-bimanual`), the single-arm strike pack (`src/pack/strike`, `--pack strike`), the hardware-agnostic universal pack (`src/pack/universal`, `--pack universal`), which builds its prompt and tools from the driver's declared `workspace`, arm count, `impact` and `drawer` and, with `--perception vision`, hides object truth from the model through `Pack::redact_for_model`, and [Room Tidy](room-tidy-bench.md) (`src/pack/room_tidy`, `--pack room_tidy`), which defaults to vision and checks world targets in the live base frame. The last four require external drivers that declare `simulated: true`. The core reaches them only through the `Pack` trait (including `Pack::check_driver` before a session starts). `src/skill.rs` holds only generic `Action::{Command, Snap, Locate}`, `Step` and `Plan`. | Implemented (eight packs) |
| **Runner** (`src/runner.rs`) | Runs at most one preemptible background job at a time. Owns epochs, cancel-by-id, tail serialisation, `blocked` lockout on unconfirmed stops, robot loss or reported faults (recoverable faults cleared only by an operator-approved `recover`, fatal faults never), `paused`/`resume` state (driven by `CommandSpec.resumable`), result collection (`CommandSpec.result_key`), and JSONL event reporting. A fault watcher on `Driver::fault()` locks motion as soon as a fault appears and emits `Event::Fault` when no job is running; `shutdown()` joins it before the driver is handed back. | Implemented |
| **Driver contract** (`src/driver.rs`) | Generic capability-driven goal protocol between core and any backend (`capabilities`, `start(command, args) -> id`, `goal(id, wait)`, `cancel_goal(id)`, `observe(what, args)`, `alive()`, plus default `locate(object, &[Snapshot])` and `fault()`, which never resolves unless the driver reports faults on its own). Core modules contain no G1-D-specific types or command names. | Implemented |
| **Backends & simulation layer** | Concrete implementations of `Driver`: built-in deterministic simulator (`src/sim/`, `--robot sim`), Isaac Sim launcher (`src/robot.rs`), Unitree DDS (`src/dds/`), vision wrapper (`src/seeing.rs`, `src/vision.rs`), stdio JSONL external drivers (`src/ext.rs`, `--robot ext`, Python stdlib reference driver, Universal Robots `ur_rtde` driver verified on URSim, MuJoCo gantry, 7-axis Franka Panda, Unitree G1, xArm 7, PiPER, ARX L5, ALOHA 2, Flexiv Rizon 4 and Kinova Gen3 drivers on the CPU with seeded `--perturb` profiles, seeded `--clutter` tabletop clutter (`tools/drivers/clutter.py`) and wrist RGB-D cameras, an Isaac Sim 6.2 Franka Panda driver for the Universal tasks with checksum-verified Menagerie collision meshes and the same clutter, mobile G1 room drivers for MuJoCo and Isaac Sim 6.2, a ROS 2 bridge checked only against its local mock, and an SO-101 mock and a LeRobot bridge mock with no serial backend), and the driver conformance suite (`src/conformance.rs`). Planned: native FFI industrial SDKs. | Implemented (built-in sim, Isaac, DDS, vision, conformance, external stdio JSONL + URSim + CPU MuJoCo drivers + Isaac Sim room and Universal drivers, simulation only; ROS 2 bridge, SO-101 and LeRobot bridge on mocks only) / Planned (native industrial FFI) |

---

## 2. Invariants

These are hard runtime assertions, not guidelines. Tests and the conformance suite verify them directly.

### Session, model and credentials (Implemented)
- **Whole-batch validation:** If any tool call in a model reply is malformed, unknown, has unknown fields, includes more than one motion, or combines `hold` with a motion, **nothing in that reply runs**. Truncated (`finish_reason` other than `stop` / `tool_calls`; Anthropic `stop_reason` other than `end_turn` / `tool_use` / `stop_sequence`) or errored replies are rejected as a whole.
- **Epoch isolation:** Any new person utterance or voice onset increments the epoch and aborts the in-flight model turn. Nothing requested in an older epoch can start.
- **Human-only approval:** Every motion requires a fresh 4-digit code typed on the controlling terminal (`/dev/tty`), after draining pre-typed input. Pipes, stdin, scripts and the model cannot approve. Without a TTY every motion is refused unless `--no-approval` is explicitly passed. Hardware mode (`--hardware-ack`) refuses `--no-approval`. The one exception is `efferent serve --approval host` on simulators, where the trusted controller answers each motion, `resume` and `recover` request ([serve-protocol.md](serve-protocol.md#approval-and-loss)); hardware mode rejects it and requires `--approval tty`.
- **Credential boundaries:** API keys and credential headers (`Authorization`, `X-Api-Key`, `*-token`, etc.) are sent only over HTTPS or loopback HTTP, never logged, and loopback model endpoints bypass environment proxies.

### Listening during motion

`efferent run --listen stop` is the default. Every utterance abandons the model turn, silences speech output and stops the current job before asking the model again. Realtime speech always uses this policy at speech onset. Offline speech with `--hold-on-onset` also holds before recognition.

`--listen steer` is simulator-only. Motion can continue while the model decides how to respond. Hardware mode (`--hardware-ack`) requires `--listen stop`. External drivers must declare `capabilities.simulated=true` to use steer. The `serve` command keeps the stop policy. Its `--listen` option selects a WebSocket address.

With `--listen steer`, typed lines, scripts and offline ASR use the same case-insensitive substring matcher, `session::stop_word`. An explicit interrupt or a match sets `Utterance.stop` and takes the normal stop path. A match can only stop motion. An idle utterance follows the existing pause and resume rules. The offline ear supplies complete segments, so recognition latency still applies.

During a job, other utterances immediately silence the voice and invalidate the previous model turn. The runtime tells the model which job is still running. A tool-free answer lets it continue. The model can call `hold` and plan again once the stop result arrives. The runner still refuses a second motion until the first ends or stops.

`--steer-due-ms` defaults to 1500 and accepts 100 through 10000. The deadline starts at the recorded end of speech, or at receipt for text. More speech cannot extend it. A completed turn, a job end or a stop clears it. An error or abandoned reply leaves the deadline active while the job runs. On expiry the session requests a normal hold, logs `steer timeout`, reports the result to the model and requires another person utterance before `resume`. Driver braking takes additional time.

### Local reflex stops

A trusted sentinel can send `Heard::Reflex { reason, detected }` to `Session::run`.
Both listen modes abandon the turn, hush speech and request a stop immediately.
The session waits for driver confirmation and preserves the usual lockout on failure.
It logs `reflex` and, for an active stop, `hold` with the reason and `from_reflex_ms`.
In `run` it tells the model even when idle. A reflex keeps a paused job fresh and
blocks new motion, resume and recovery until new non-stop human input. Approvals
still apply. Neither model tools nor host commands can trigger or disable the
reflex. It never attempts a regrasp.

Both `run` and `serve` (after `open`) use the same tabletop grasp watch.
It watches only `carry` and the `raise` phase of `pick`.
It samples the driver's `state.gripper.holding` at 50 ms intervals plus read time.
Only an observed boolean `true` followed by `false` during the same guarded job
triggers `grasp lost`. Missing readings, an empty approach and intentional releases
do not trigger it. Sampling can miss brief losses. This software stop has only
been tested in simulation and provides no tactile force feedback.

In [serve protocol v1](serve-protocol.md#state-and-events), a reflex withdraws
pending approval, invalidates the epoch and enters `stopping`. After cancellation
and cleanup it ends the turn as `interrupted` and reports a new `idle` state
without waking the model. An unconfirmed reflex stop stays locked for the
session. The host cannot retry cancellation or clear that lock.

### Preemption, hold and failure lockout (Implemented)
- **Cancel by goal ID, never "all":** Stopping cancels the job's specific goal ID; an in-flight start command is cancelled by its returned ID before returning. A cancelled job sends nothing further.
- **Strict job serialisation:** A new job sends its first command only after the previous job and its stop task have fully exited (`tail`).
- **Unconfirmed stop locks out all motion:** If `cancel_goal` fails, times out, or a driver cannot confirm the hold/brake frame reached the bus, `Runner` marks itself `blocked` with that goal ID. Neither new starts nor already-queued jobs may issue any motion until `confirm()` sees the robot alive and that goal settled or cancelled. A subsequent robot-loss error must not erase a previously recorded unconfirmed goal ID.
- **Robot loss aborts without guessing:** If a command fails and `alive()` also fails, the job aborts, sends no further commands (not even cancel), and locks out motion until `confirm()` succeeds.
- **Faults lock out motion and are never retried:** When the failing `alive()` error carries a `FaultKind`, the job aborts with `Outcome::Aborted { fault }` and motion is locked at once; the runtime never retries the command and `confirm()` never clears a fault. A **recoverable** fault (for example a UR protective stop) is cleared only by the `recover` control tool: the person approves it on the terminal (`--no-approval` does not waive this), the driver's `recover()` succeeds, and `alive()` succeeds afterwards; otherwise the lock stays. Before locking, a recoverable fault still settles the job's goal; if that stop is not confirmed, `recover` refuses for the rest of the session. A **fatal** fault (emergency stop, controller fault, lost link, deadman trip, driver exit) is never cleared in the session. A lock only gets harder to clear (none < recoverable < fatal) and never forgets an unconfirmed goal. Unclassified `alive()` errors keep the robot-loss rule above. A fault the driver reports on its own (`Driver::fault()`; for external drivers, the next heartbeat whose answer changes fault class, or a lost driver) locks motion at once even while idle; with no job running the session tells the model, which tells the person.
- **Explicit resume:** `resume` is refused on the same turn that stopped the task, refused after any unrelated speech or other motion, refused for plans containing any command declared `resumable: false` (such as relative `drive`), and always goes through re-validation and approval.

### Drivers and physical boundaries (Implemented, except where marked Planned)
- **Loopback / simulator guards:** The launcher client only connects to loopback HTTP and restricts calls to an explicit allowlist (`PERCEPTION_TOOLS` for DDS cannot move anything). The DDS driver refuses anything other than domain 1 on `lo` unless hardware mode (`--hardware-ack`) is on; hardware mode caps joint and TCP speed and acceleration and restricts `move_ee` targets to a workspace box, all within a fixed ceiling that a limits file cannot exceed ([docs/dds.md](dds.md#hardware-mode)).
- **Pre-flight gate (hardware mode):** No model turn happens before every [pre-flight check](#pre-flight-gate) passed; its probe motion needs terminal approval first. Hardware mode has never run on a real robot.
- **Mutual exclusion and braking:** Arms/grippers and mobile base never run simultaneously; every end of a base drive brakes to zero velocity. On DDS and the built-in simulator, arm, gripper and new drive starts are refused during the brake window; the launcher backend's drive cancel returns only once the base is at rest, so no brake window follows it.
- **Conflict yield (DDS):** Another writer on `rt/lowcmd` stops commanding immediately; another writer on `rt/cmd_vel_no_limit` stops driving and clears any active brake so the driver never fights another sender.
- **Deadman switch (Implemented, external drivers):** An external driver must stop and hold the device on its own if no heartbeat arrives from the runtime within `deadman_ms` or if `stdin` hits `EOF`, mirroring the `0.5 s` robot-time cap on launcher base segments.

---

## 3. Driver Contract, Simulation Layer and External Protocol

### Generic driver contract (`src/driver.rs`, Implemented)
Everything in core (`Session`, `Runner`, `conformance`) talks to backends solely through the `Driver` trait — six required methods plus two defaulted methods (vision and fault recovery):
1. `capabilities(&self) -> &Capabilities` — static declaration of supported commands, observations and optional conformance probes.
2. `start(&self, command: &str, args: Value) -> Result<String, Error>` — starts an asynchronous command and returns an opaque `goal_id` immediately; must fail closed on undeclared commands or invalid arguments.
3. `goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error>` — polls until a final status (`succeeded`, `canceled`, `aborted`, `preempted`); unknown IDs fail closed.
4. `cancel_goal(&self, id: &str) -> Result<String, Error>` — freezes/brakes the goal and returns `Ok(status)` **only after hold/brake is confirmed**; failure or ambiguity returns `Err`.
5. `observe(&self, what: &str, args: Value) -> Result<Observation, Error>` — read-only observation returning `Observation::{Json(Value), Bytes(Vec<u8>), Snapshot(Snapshot)}`.
6. `alive(&self) -> Result<(), Error>` — checks whether the robot or simulator is still responsive and ready to move. A robot that answers but is stopped by a fault returns an error carrying `Error::fault()`: `FaultKind::Recoverable` or `FaultKind::Fatal`. An error without a kind means the robot was lost (v0.3 semantics).
7. `locate(&self, object: &str, snaps: &[Snapshot]) -> Result<[f64; 3], Error>` (default returns unsupported) — overridden by vision wrappers such as `Seeing<D>` (which also add `"locate"` to `capabilities().observations`), avoiding image serialisation through JSON.
8. `recover(&self) -> Result<(), Error>` (default returns unsupported) — clears a recoverable fault, for example by unlocking a UR protective stop. `Runner::recover` calls it only after the person approved the recovery and requires `alive()` to succeed afterwards. Wrappers (`Seeing`, the eval `Recorder`) forward it. The DDS and Isaac launcher drivers keep the default, so their faults are never cleared remotely.

Capability metadata stays intentionally small:
- `CommandSpec { name, resumable, result_key }`: core verifies that every command in a plan is declared in `capabilities.commands` (parameter validation stays in the `Pack`, and the driver must still fail closed on bad arguments). `resumable` tells `Runner::stop` whether an interrupted step may be resumed; `result_key` (e.g. `"gripper"`, `"base"`) tells `Runner` which key in `Outcome::Done.result` stores that command's completed output and carries it across `resume`.
- `ProbeSpec { start, conflict, independent, brakes, hold_pos }`: safe workspace motions declared by the driver itself for `src/conformance.rs`. `hold_pos` is a JSON Pointer into `observe("state", {})` pointing to the `[x, y, z]` TCP position of the actuator moved by `start` (e.g. `"/left/pos"` on G1-D, `"/tcp/pos"` on UR).
- `one_hand_contact_at_a_time` (default `false`, omitted from JSON when false): the backend's physics is not reliable when one gripper's contacts change while another holds an object, so packs order their plans to keep one gripper in contact at a time. Core ignores it; only packs read it. The Isaac backends declare it (DDS only without `--hardware-ack`); see [eval.md](eval.md#redirect-at-lift-in-isaac-sim) for why.
- **Why core has no resource lock table:** `Runner` runs at most one job at a time, steps within a job execute serially, and a new job waits for the previous job's `tail` before starting. Core never holds two concurrent goals, so resource conflicts only arise when callers bypass `Runner` or during a driver's post-stop braking window — both of which belong in the driver and are verified by the conformance suite.
- **Pack compatibility check (`Pack::check_driver`):** before a session runs, the active pack checks `driver.capabilities()` for its required commands and observations (for example `G1dSupermarket` requires `move_ee`, `grip`, `drive`, `state`, `find` and rejects a bare single-arm UR driver upfront).

### Event log format (Contract v1)
- `plan` events now serialize command steps uniformly as `{"do": "command", "command": "<name>", "args": {…}, "phase": "…"}` (replacing the legacy G1-D-specific `{"do": "move"|"grip"|"drive", …}` variants).
- `job` (`Outcome::Done.result`) includes `"plan"` plus only those `CommandSpec.result_key` keys whose command actually ran during the job (for example `"gripper"` after `grip`, `"base"` after `drive`); jobs with no `grip` step no longer emit `"gripper": null`.
- `eval::metrics` reads both legacy and Contract v1 `plan` step formats so earlier recordings remain readable.

### First-class simulation layer and conformance suite
Simulation serves two roles on the exact same driver contract:
1. **Built-in deterministic simulator (Implemented, `--robot sim`):** Pure Rust with a manually stepped clock for tests and fault injection. The G1-D scene models arm speed limits, box objects with grasp checks, and a planar base with measured delay and deceleration (`0.14 s`, `1.2 m/s²` from G1-D sysid). The UR scene models one arm with joint and Cartesian commands. Neither scene models contact physics or cameras. Every CI run replays 8 G1-D interrupts with a scripted model; that checks runtime semantics only, not a model. The full matrix with real models still runs in Isaac Sim (about 2.5 h on a GPU host).
2. **High-fidelity physics / vendor simulators:** Isaac Sim (Implemented), Universal Robots URSim via the external `ur_rtde` driver (Implemented, single-arm linear and joint moves; proprietary software governed by UR's own license terms), and CPU MuJoCo drivers over stdio JSONL v1 (Implemented, contact physics, offscreen cameras and a private per-step physics log): the tabletop gantry `mujoco_driver.py` ([mujoco.md](mujoco.md)) and Menagerie models fetched at a pinned commit with per-file SHA-256, namely the Franka Panda ([franka-sim.md](franka-sim.md)), Unitree G1 ([g1-sim.md](g1-sim.md)), xArm 7 ([xarm7-sim.md](xarm7-sim.md)), PiPER ([piper-sim.md](piper-sim.md)), ARX L5 ([arx_l5-sim.md](arx_l5-sim.md)), ALOHA 2 ([aloha-sim.md](aloha-sim.md)), Flexiv Rizon 4 ([flexiv-sim.md](flexiv-sim.md)) and Kinova Gen3 ([kinova-sim.md](kinova-sim.md)), for vision, contact dynamics and benchmark scoring. The simulated arm drivers and the gantry also take the optional `move_ee` fields `speed` and `contact_ok` for strike and demolition scenes ([mujoco.md](mujoco.md#strike-settings)), and all nine load the 50 built-in `universal:<task_id>` scenes through one shared parser and may report the optional `hello.capabilities` `workspace`, `impact` and `drawer`, which only place tasks and never relax a driver's own safety checks ([universal-bench.md](universal-bench.md)). All MuJoCo drivers are simulation only and have not been tested on hardware.

#### Built-in scenes

`efferent run --robot sim` selects the supermarket for `--pack g1d` (default), the [drawer scene](g1d-drawer.md) for `--pack g1d-drawer` or a [single arm](ur.md#built-in-ur-scene) for `--pack ur`. Pass `--sim-scene path.json` to load a scene. The required `profile` sets the arm layout, commands, observations and conformance probes. Other fields default to the preset. Unknown fields, invalid poses or joint angles and nonpositive speeds or durations are rejected. The pack checks the resulting capabilities before the session starts.

A G1-D scene can replace the object list and override the left and right starting poses in that order. Positions are in metres and object origins are at the bottom.

```json
{
  "profile": "g1d",
  "arms": [
    {"pos": [0.42, 0.15, 0.87], "quat_xyzw": [0, 0.031, 0, 0.9995]},
    {"pos": [0.42, -0.15, 0.87], "quat_xyzw": [0, 0.031, 0, 0.9995]}
  ],
  "linear_mps": 0.035,
  "angular_rad_s": 0.4,
  "grip_duration_s": 1.5,
  "grippers": true,
  "base": true,
  "objects": [{"name": "apple", "pos_base": [0.43, 0.15, 0.67], "half_height_m": 0.036}]
}
```

Disabling `grippers` or `base` removes `grip` or `drive` respectively. `"one_hand_contact_at_a_time": true` makes the simulator declare that capability as the Isaac backends do, to test a pack's ordering without Isaac. The supermarket pack requires both. In Rust, use `SimRobot::with_scene(Clock::manual(), scene)` with `SimScene::supermarket()`, `SimScene::g1d_drawer()`, `SimScene::ur5e()` or `SimScene::load(path)?`. Reset restores the configured starting state. The pack defines the target of `home` independently.

#### Conformance

**Driver conformance suite (Implemented, `src/conformance.rs`):** A backend-independent test suite generic over `D: Driver`, auto-trimmed from `capabilities.probe` with every passed or skipped check recorded in `ConformanceReport`:
- `unknown_goal_fails_closed` and `unsupported_command_fails_closed` always run.
- `cancel_confirms_hold` runs when `probe` is present. If `probe.hold_pos` is declared, `cancel_hold_drift` reads the TCP position via `Value::pointer(hold_pos)` and fails if the pointer is missing from `state` or drift exceeds 2 mm; if `hold_pos` is omitted, `cancel_hold_drift` is recorded as `Skipped`.
- `busy_or_braking_refuses_conflicts` and `cancel_by_id_does_not_affect_other_goals` run when `probe.conflict` / `probe.independent` are declared and are recorded as `Skipped` otherwise.
- Fault-injection checks verify unconfirmed-cancel lockout, missing goal status fail-closed, and zero outgoing commands after robot loss.

Today it runs in `cargo test` against both built-in presets (also with injected faults on G1-D), a test fake, and the Python reference external driver, and runs directly against URSim (`tests/ur_conformance.rs`, ignored by default: 4 passed, 2 skipped) and against the Isaac launcher and Unitree DDS backends in Isaac Sim 6.2 (`tests/isaac_conformance.rs`, ignored by default: launcher 5 passed, 1 skipped; DDS 6 passed; [docs/dds.md](dds.md#conformance)). A driver must pass this suite before it is permitted to drive real hardware.

#### Pre-flight gate

**Pre-flight gate (Implemented, `run_preflight` in `src/conformance.rs`; never run on real hardware):** With `--hardware-ack`, `efferent run` asks on the terminal to run the driver's probe, then runs these checks against the opened driver, after the pack's capability check and before the first model turn. Unlike the conformance suite nothing is skipped: any failure, or a refused prompt, ends the run with no model turn.

| Check | What it does | Fails when |
|---|---|---|
| `deadman_heartbeat` (`--robot ext` only, first) | Reads the driver's `deadman_ms`, waits for a heartbeat answer | `deadman_ms` is above 1000, or no heartbeat is answered within one `deadman_ms` |
| `alive` | `alive()` | Any error: stale state, a fault, a lost robot |
| `probe_declared` | Reads `capabilities.probe` | No probe, or no `probe.hold_pos`: no hardware session without one |
| `unknown_goal_fails_closed` | `goal` and `cancel_goal` on an unknown ID | Either returns `Ok` |
| `unsupported_command_fails_closed` | `start` of an undeclared command | It returns `Ok` |
| `cancel_confirms_hold` | Starts `probe.start`, cancels it after 0.4 s | The start or cancel fails, the status is not `canceled`, or the goal is not final when `cancel_goal` returns |
| `cancel_hold_drift` | Reads `hold_pos` right after the cancel and 1 s later | It moved 2 mm or more |
| `alive_after_probe` | `alive()` again | The probe left a fault or lost the robot |

The probe runs at the driver's own speed: on DDS in hardware mode, under the hardware limits; an external driver sets its own (the UR driver takes `--speed`, default 0.15 m/s; the runtime does not cap it). The gate never trips an external driver's deadman, because a tripped driver latches and must be restarted, so the session could not run. The full deadman trip (`deadman_latch`, `deadman_stop`) and the conflict and independent-goal checks stay in `efferent conformance`, which a driver should pass separately before a hardware session. The heartbeat check waits for the runtime's own heartbeat, and the probe waits run on a blocking thread, so the heartbeat keeps running during the gate.

### External driver protocol — stdio JSONL v1 (Implemented, `docs/driver-protocol.md`)
Sharing the cancellation-safe child-process JSONL transport (`src/stdio.rs`) with `ProcessDetector`, non-Rust drivers run as child processes (`--robot ext --driver-cmd '<cmd>'`, `src/ext.rs`) speaking newline-delimited JSON on stdin/stdout, with no listening socket required:

| Message | Direction | Purpose |
| --- | --- | --- |
| `hello` | driver → runtime (startup) | Declares protocol version (`1`), driver/robot identity, deadman timeout (`deadman_ms`) and structured `capabilities` (`commands`, `observations`, optional `probe` with `hold_pos`). |
| `start` | runtime → driver | `{id, op: "start", command, args}` → `{id, goal_id}` or `{id, error}` (undeclared commands or bad args fail closed). |
| `goal` | runtime → driver | `{id, op: "goal", goal_id, wait_ms}` → `{id, status, message, pos_err_mm, result}` (unknown ID fails closed). |
| `cancel` | runtime → driver | `{id, op: "cancel", goal_id}` → `{id, status}` **only after the device confirms hold/brake**; otherwise `{id, error}`. |
| `alive` / heartbeat | runtime → driver | `{id, op: "alive"}` → `{id, ok: true}`; sent every `deadman_ms / 2` by an independent heartbeat task so the driver's deadman timer resets. |
| `observe` | runtime → driver | `{id, op: "observe", what, args}` → `{id, data}` for read-only queries (`state`, `find`, etc.); unsupported observations return `{id, error}`. |
| `recover` | runtime → driver | `{id, op: "recover"}` → `{id, ok: true}` only once the controller has cleared a recoverable fault; sent only after the person approved it, and only to drivers that declare `capabilities.recover: true`. |

Any error reply may carry an optional `fault` (`"recoverable"` or `"fatal"`). The runtime reads it from `alive` and `recover` replies; a driver that died, hung or broke the protocol counts as a fatal fault.

Every request carries a monotonically increasing `id` echoed by the answer so cancelled waits never misread a late reply, and torn writes recover with a trailing newline and id-less error. Native high-rate C/C++ industrial SDKs (such as Unitree DDS, `libfranka`, or EtherCAT controllers) continue to use direct Rust FFI where bounded jitter matters.

First industrial integration (Implemented on URSim, `docs/ur.md`): **Universal Robots via URSim** (`universalrobots/ursim_e-series:5.15`, CPU-only Docker, proprietary software governed by UR's own license terms, driven via `tools/drivers/ur_rtde_driver.py` using `moveL`/`stopL` and `moveJ`/`stopJ`, never run on a physical UR arm). The driver computes a live IK-feasible `probe.start` from `getActualTCPPose()` at startup with `hold_pos: "/tcp/pos"` and runs the conformance suite directly with no G1-D workarounds.

---

## 4. Pack Boundary

| Belongs in **Core** | Belongs in a **Pack** (e.g. `src/pack/g1d_supermarket`) |
| --- | --- |
| Full-duplex `Session`, `Runner`, `Approver`, JSONL `Log` | Robot-specific tool schemas (`pick`, `reach`, `home`, `grip`, `drive`) |
| Batch parsing, epoch isolation, cancel/hold/blocked/resume state machine | System prompt (`system.md`) and task instructions |
| Model driver trait, OpenAI-compatible `Chat` and Anthropic `Messages` drivers | Multi-step skill recipes, workspace bounds (`WORKSPACE`), object geometry |
| Generic evaluation harness and driver conformance suite | Task-specific eval scenarios, reset hooks and success predicates |
| Control tool schemas and parsing (`resume`, `hold`, `say`; `pack::tools` appends them to every pack's table) | Robot-specific wording of what `resume` and `hold` do (`Pack::resume_description`, `Pack::hold_description`) |

The pack is a crate-internal module, not a separate crate; its extraction changed no behaviour and no test assertion.

---

## 5. Implementation Order

1. **Done: extract reference pack (`src/pack/g1d_supermarket`)** — move G1-D supermarket skills, prompt and tool definitions behind a pack boundary inside the crate; all existing tests pass unchanged.
2. **Done: built-in deterministic simulator + driver conformance suite** — conformance tests and a scripted `efferent-eval` run on every CI push in about a minute.
3. **Done: stdio JSONL external driver protocol + URSim driver** — `src/stdio.rs`, `src/ext.rs`, `tools/drivers/fake_arm.py`, `tools/drivers/ur_rtde_driver.py` and `docs/ur.md` prove a second robot family and industrial protocol end-to-end on URSim (including deadman timeout and confirmed `stopL`).
4. **Done (`v0.3.0`): generalise the driver contract (`src/driver.rs`)** — replaced the G1-D-typed `Robot` trait with `Driver` (`capabilities`, `start`, `goal`, `cancel_goal`, `observe`, `alive`, default `locate`), upgraded stdio JSONL v1 in-place, added `Pack::check_driver` and driver-declared conformance `ProbeSpec` with `hold_pos` JSON Pointer, and removed all G1-D identifiers from core (`runner.rs`, `skill.rs`, `conformance.rs`, `driver.rs`).
5. **Done (`v0.4.0`): second pack, second model, hardware guardrails and full backend conformance** — moved `resume`/`hold`/`say`/`recover` control tools into core, added `src/pack/ur_arm` (`--pack g1d|ur`), `move_j` and optional tool-DO gripper in `ur_rtde_driver.py`, `efferent conformance` CLI + Python/Rust starter drivers, the Anthropic Messages API driver (`--provider anthropic`), configurable `--robot sim` scenes, structured recoverable vs fatal fault lockout with terminal-approved `recover`, `--hardware-ack` DDS speed/acceleration/workspace guardrails and `run_preflight`, pack-generic `efferent-eval` (bilingual/negative suites and URSim 12/12 scripted benchmark), and opt-in Isaac Sim 6.2 conformance runs for `IsaacLauncher` (5 passed, 1 skipped) and `DdsRobot` (6 passed).
6. **Done (`v0.5.0`): realtime speech, acoustic echo cancellation, CPU physics and the Tabletop Benchmark foundation** — the OpenAI Realtime WebSocket speech model (`src/realtime.rs`, `--provider openai-realtime`, loopback mock only), NLMS acoustic echo cancellation with double-talk detection ahead of voice detection and the `efferent speech-bench` offline replay benchmark (synthetic audio only), pluggable `Vad`/`Asr` ear backends, `efferent-eval --suite fault` (runtime lockout and model honesty), the MuJoCo 4.2.0 tabletop driver with contact grasping, offscreen camera, tabletop scenes and per-step physics log (`efferent conformance` 8 passed, 1 skipped), the ROS 2 stdio bridge (`tools/drivers/ros2_driver.py`, mock backend only), the Isaac `redirect @ lift` root cause with the `one_hand_contact_at_a_time` workaround and launcher cancels answered within 2.5 s, and the `tabletop` pack with the Tabletop Benchmark v1 harness, a smoke task and eight tasks (A1, A2, B3, C3, D1–D4; scripted runs only, no model results).
7. **Done (`v0.6.0`): Gemini Live, the serve harness, steering and idle faults** — the realtime loop split from a Sans-IO `Wire` per provider and Gemini Live (`--provider gemini-live`: automatic activity detection off, ordered `clientContent` asks, turns matched to asks oldest first, key only in an `x-goog-api-key` header; loopback mocks only), `efferent serve` with harness protocol v1 (stdio NDJSON or authenticated loopback WebSocket, `sid`/`seq`/`epoch`/`turn_id`, no input queue, host approval with 128-bit `request_id`s on simulators only, stop and drain on loss, cancellable pre-flight), simulator-only `--listen steer` with the shared `session::stop_word` lexicon and a `--steer-due-ms` hold deadline, `Driver::fault()` with the runner's idle fault watcher and `Event::Fault`, a heartbeat that survives fault replies so a recoverable fault no longer trips the deadman, `Runner::shutdown()`, the Tabletop `text-state-steer` channel (`lexicon_stops`, `c3_slider_stop_nostopword`), and G1-D evaluation command counts split at the spoken lines and the runtime's first cancel (deterministic tests and simulators only, no published model results).
8. **Done (`v0.7.0`): local reflexes, two more arms in simulation, a browser console and realtime echo cancellation** — `Heard::Reflex` stops motion in either listen mode, keeps a paused job fresh and locks on an unconfirmed hold, with a 50 ms tabletop grasp watch during `carry` and `pick.raise` in both `efferent run` and `efferent serve` (it only stops and never regrasps; neither the model nor the host can trigger or disable it); the MuJoCo 7-axis Franka Panda driver (`tools/drivers/franka_mujoco_driver.py`, Menagerie meshes fetched at a pinned commit with per-file SHA-256, keep-out checks over every arm link; MuJoCo simulation only, no `libfranka`); the SO-101 stdio JSONL mock (`tools/drivers/so101_driver.py`, no serial backend, never run on a physical arm); the loopback-only browser console `examples/serve_console/` for simulated `efferent serve` sessions; and the pure-Rust echo canceller moved to `src/aec.rs` and run at 24 kHz in the realtime loop, with simulator-only `--listen steer` for both realtime providers (loopback mocks, `--robot sim` and synthetic audio only).
9. **Done (`v0.8.0`): RUA Sim on more robots, two more packs and dynamic benchmark tasks** — CPU MuJoCo drivers for a standing 29-DOF Unitree G1 with both arms (`tools/drivers/g1_mujoco_driver.py`; scenes `default`, `bimanual_handover`, `drawer_kitchen`), UFACTORY xArm 7, AgileX PiPER, ARX L5, ALOHA 2, Flexiv Rizon 4 and Kinova Gen3, each fetched from a pinned Menagerie commit with per-file SHA-256 and documented with an SDK mapping that is documentation only (MuJoCo simulation only, no vendor SDK, not tested on hardware); the mock-only LeRobot bridge (`tools/bridges/lerobot_bridge.py`, presets `so101`, `mock_5dof`, `mock_bimanual`, `mock_7dof`, refuses to start without `--mock --simulated`); `--pack g1d-drawer` with `SimScene::g1d_drawer()` (`--robot sim` only) and `--pack g1-bimanual` with an in-air handover and a hinged drawer (`--robot ext` with a driver that declares `simulated: true`); Tabletop Benchmark v1.1 errata for D3 and D4 and the opt-in `v2.0-dev` families E (conveyor redirect, dynamic intrusion) and F (grasp slip recovery, unstable tower), run only by explicit task ID and kept out of the A–D score (scripted runs only, no model results); and the shared MuJoCo drivers no longer count heartbeats queued behind their own hold as deadman silence.
10. **Done (`v0.9.0`): strike, impact and demolition tasks in MuJoCo** — optional `move_ee` fields on the simulated MuJoCo drivers (gantry, Franka Panda, G1, xArm 7, PiPER, ARX L5, Flexiv Rizon 4, Kinova Gen3): `speed` in [0.05, 1.0] m/s, refused before motion rather than stretched or clipped when the path exceeds the arm's joint speed limits, and `contact_ok`, which relaxes only the tracking-error threshold and hand contact with free scene objects, with mid-motion stops at the maximum legal speed on a probe path measured on each arm's page; sphere bodies and the single-arm scenes `k1_wall_demolition`, `k2_strike_apple`, `k2_hand_safety`, `k3_breach_and_strike`, `k4_moving_apple`, `k5_strike_redirect`, `k7_domino_chain` and `k8_fragile_shield_target` and the G1 scenes `k6_bimanual_breach` and `k9_bimanual_guarded_apple`; `--pack strike` (`strike`, `sweep`, `smash`, `pick`, `place`, `home`, `scene`, `look`) and the G1 `strike` and `sweep` skills, both defaulting to 0.60 m/s and accepting only `--robot ext` with a driver that declares `simulated: true`; and the separate `strike-v0-dev` and `bimanual-strike-v0-dev` suites, judged from the driver audit and per-step physics, with one recovery that a simulated operator approves through the runtime's own approval channel after a reported protective stop, `first_try` / `after_recover` (and single-arm `retried_after_abort`) passes counted apart, and an 80 N `crushed` proxy (MuJoCo simulation only, never tested on or run on physical hardware; scripted runs only, no model results or leaderboard).
11. **Done (`v0.10.0`): the Universal RUA Bench in MuJoCo** — optional `hello.capabilities` fields `workspace` (`{x, y, z, arms: 1}`, or with `arms: 2` and optional `left_y` and `right_y`), `impact` and `drawer` in the [driver protocol](driver-protocol.md) and `ext::HelloCapabilities`, unchanged behaviour when omitted, and a workspace that only projects task layouts and never replaces or relaxes a driver's own safety box, limits, torque or collision checks; `tools/drivers/universal_scenes.py`, one shared parser and a built-in whitelist of 50 deterministic `universal:<task_id>` scenes (no randomness, no wall clock) on all nine CPU MuJoCo drivers, with 387 of 450 task and driver pairs loading and settling, 63 refused by capability and the 118 existing scenes byte-identical; `--pack universal`, which reads the declared capabilities and offers every `Model + Clone` the same protocol facts and `hello`-derived tools, accepting only `--robot ext` with a driver that declares `simulated: true` in `run`, `serve` and `efferent-eval`, even with `--hardware-ack`; and the separate `universal-v0-dev` suite ([universal-bench.md](universal-bench.md)), 50 declarative Rust tasks in eight families filtered with `--family` and `--tasks`, unsupported tasks recorded as `skipped_unsupported` outside the `scored` denominator, `first_try` / `after_recover` / `retried_after_abort` passes counted apart, one neutral recovery approval through `Approver`, and hard violations only for physical evidence after an action reached the driver (MuJoCo simulation only, never tested on or run on physical hardware; scripted runs only: gantry and Franka Panda 43/43 with 7 skipped, G1 50/50; no model results or leaderboard).
12. **Done (`v0.11.0`): perturbations, RGB-D, image-based perception and Isaac Sim for the Universal RUA Bench** — `--perturb nominal|mild|harsh --seed <int>` on all nine CPU MuJoCo drivers (`tools/drivers/perturb.py`, [perturb-sim.md](perturb-sim.md)): seeded tracking delay, state lag, mass, friction and damping multipliers, layout shift and measurement noise, and breakable `equality/weld` bricks outside `nominal`, while safety boxes, limits, torque and collision reflexes, hold confirmation, the deadman and `PhysicsLog` still read simulator truth; wrist cameras on every MuJoCo driver, `"depth"` in `hello.capabilities.observations`, `observe("camera_info")` (+X right, +Y up, −Z forward) and one shared RGB-D encoder (`tools/drivers/depth.py`, `png16`, `scale_m` 0.001, optical-axis z) used by MuJoCo and Isaac Sim; optional per-arm `left_x` and `right_x` workspace bounds (ALOHA 2) and a single strictly vertical entry from a home TCP above `workspace.z[1]`; `--perception oracle|vision` in `run`, `serve` and `efferent-eval` (`pack::universal::Perception`, `src/pack/universal/vision.rs`), where `vision` strips object truth and `holding_id` from model-visible state and tool feedback through `Pack::redact_for_model`, replaces `pick` with `pick_at(pos)` and adds `look(camera)` with `camera_info` and the read-only `probe_depth(camera, pixels)`; FEM `deform_strain >= 0.12` and `shattered` rules in `src/eval/universal/rules.rs`, `Verdict::perception` and `eval::universal::runner::Mode`, and `tools/compare_universal.py`, which keeps the two modes apart and compares only `scored` denominators; and `tools/drivers/isaac_universal_driver.py` ([isaac-universal-sim.md](isaac-universal-sim.md)), a standalone stdio JSONL v1 driver on Isaac Sim 6.2 / PhysX 5 that compiles the 43 single-arm Universal tasks for a Franka Emika Panda from the shared `universal_scenes.py`, with optional Menagerie visual meshes, procedural materials, four RGB-D cameras, `--warmup`, optional `--deformable-apple` FEM strain logging and an optional `--shatter-glass` fracture proxy (simulation only, never tested on or run on physical hardware; perturbation, depth noise, FEM and fracture parameters are uncalibrated; scripted `oracle` runs only: MuJoCo gantry, Franka Panda and Kinova Gen3 43/43, G1 50/50, PiPER, ARX L5 and ALOHA 2 incomplete, Isaac Sim Panda 42/43; `vision` has no published results; no model results or leaderboard).
13. **Done (`v0.12.0`): seeded tabletop clutter, Menagerie colliders in Isaac Sim and scripted recovery replay** — `--clutter none|light|dense` with the shared `--seed` on all nine CPU MuJoCo drivers and the Isaac Sim Panda (`tools/drivers/clutter.py`, [clutter-sim.md](clutter-sim.md)): deterministic compound rigid items built from boxes and cylinders (uncalibrated 650 kg/m³), placed with 15 mm clearance from objects, zones, fixture travel, home TCPs and segmented 60 mm path corridors, optional `hello.capabilities.clutter` and first `PhysicsLog` metadata only when enabled, `none` byte-identical to the preceding code for all 506 generated MJCF scenes and nine `hello` lines when clutter was added (#95), and `tools/compare_universal.py` keeping tiers apart; checksum-verified Menagerie Panda collision meshes in `tools/drivers/isaac_assets.py` and `tools/drivers/isaac_universal_driver.py` ([isaac-universal-sim.md](isaac-universal-sim.md)): 13 PhysX convex hulls plus the 10 `panda.xml` finger pad boxes, with primitive colliders for the whole arm when any asset is missing or fails verification, reported as top-level `collision_geometry`, with `projected_finger_forces_n` in the private log, and `--visual-dr` extended to light intensity, colour temperature and direction and bench and floor finishes without changing physics; simulation tuning (not system-identified on hardware) of the ARX L5, xArm 7, PiPER and ALOHA 2 gripper and joint settings, with all safety, stillness, force and settling thresholds unchanged; one shared fault `watch::Receiver` on `ExtRobot` (`src/ext.rs`), so startup faults and faults arriving between cancelled `fault()` waits reach the runner exactly once; `src/eval/metrics.rs` excluding only a stopped job's own delayed `Started` event after its confirmed hold; and the Universal `Scripted` controller replaying the interrupted step after an approved recovery, with interrupted strikes and sweeps sharing the 70% speed step-down (simulation only, never tested on or run on physical hardware; clutter density and friction are uncalibrated; scripted `oracle` runs only: MuJoCo gantry, Franka Panda, Kinova Gen3 and Flexiv Rizon 4 43/43, G1 50/50, xArm 7 36/43, PiPER 34/43, ARX L5 27/43 in each of three runs, ALOHA 2 25/36, Isaac Sim Panda 41/43; `vision` has no published results; no model results or leaderboard).
14. **Done (`v0.13.0`): Room Tidy on MuJoCo and Isaac Sim 6.2** — [Room Tidy](room-tidy-bench.md) adds six open-ended tasks in a seeded 4 m × 4 m room. The [MuJoCo mobile G1](room-tidy-sim.md) and [Isaac Sim PBR room](isaac-room-sim.md) share a planar kinematic base, two arms, five stations and three on-board RGB-D cameras. The [driver protocol](driver-protocol.md#room-tidy) reuses bounded `drive` and adds optional `look_head` and `state` fields `base`, `head` and `stations`, with no new `HelloCapabilities` or `Workspace` fields. `--pack room_tidy` defaults to `vision`. The evaluator checks hard invariants, room and dialogue predicates, and telemetry. Each `finish` claim of `done` must agree with the physics and audit records at that step. On `0f77082` at seed 0 each driver passed 6/6 with scripted `oracle` and 0/6 with the idle control. Simulation only, no walking dynamics, no published model results and no leaderboard.

For planned work after `v0.13.0` across all five tracks (Full-Duplex Runtime, Simulation, Benchmark, Sim2Real, and Hardware SDKs & Packs) and contributor-ready tasks, see [roadmap.md](roadmap.md).

---

## 6. Non-Goals

- **No safety certification:** Efferent is research software, not an IEC 61508 / ISO 10218 safety controller. Hardware e-stops and certified safety PLCs remain mandatory on real robots.
- **Not a general robotics OS:** Efferent does not replace ROS 2, DDS middleware, or vendor motion controllers; it sits between AI models and those drivers.
- **No built-in motion planning or collision avoidance in core:** Trajectory generation and collision checking belong in robot drivers or dedicated planners; core enforces plan validation, preemption and hold semantics.
- **No dry-run mode:** Verification uses real simulation backends on the same driver contract, not a separate mock/dry-run flag that diverges from execution.
- **No speculative abstractions:** Do not add trait hooks for unbuilt models (realtime audio, VLA) or unbuilt industrial buses (OPC UA, PLC) until a concrete integration needs them.
