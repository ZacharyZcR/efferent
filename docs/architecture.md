# Architecture

Efferent aims to be a minimal agent runner for physical systems that is not tied to one model or one robot: the agent loop and interrupt/steer workflow of a coding agent, paired with the deterministic execution, cancellation, hold and approval guarantees required when commands move physical hardware.

Simulation is meant to be a **first-class backend** on the same contract as real hardware and industrial SDKs: the same session, runner, skills, approval checks and interruption evaluation (`efferent-eval`) should run against a simulator or a real backend by changing configuration. Today only simulators have run—Unitree G1-D (Isaac Sim, Unitree DDS, built-in simulator) and Universal Robots e-Series (URSim, single-arm linear moves only)—and Efferent has not run on real hardware.

> **Design rule:** Abstractions follow the second real user, never imagined hardware. Every section below marks what is **Implemented** today (`v0.2`) versus **Planned**.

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
| **Model** (`src/model.rs`) | Turns conversation + tool schema into one assistant reply; dropping the future abandons the turn. Currently one OpenAI-compatible chat driver (`Chat`). Realtime speech and VLA drivers are future additions; no placeholder shape is reserved in the trait until one is actually built. | Implemented (chat) / Planned (realtime, VLA) |
| **Session** (`src/session.rs`, `src/approval.rs`) | Full-duplex loop over person input, model turns and runner events; parses and validates an entire tool batch before running any call; gates every motion behind `/dev/tty` approval unless `--no-approval` is set. | Implemented |
| **Pack** (`src/pack/`) | Robot- and task-specific tool schemas, system prompt, workspace bounds, skill recipes and eval scenarios. The G1-D supermarket reference pack lives in `src/pack/g1d_supermarket`; the core reaches it only through the `Pack` trait. `src/skill.rs` keeps the generic `Action`/`Step`/`Plan`. | Implemented (one pack) |
| **Runner** (`src/runner.rs`) | Runs at most one preemptible background job at a time. Owns epochs, cancel-by-id, tail serialisation, `blocked` lockout on unconfirmed stops or robot loss, `paused`/`resume` state, and JSONL event reporting. | Implemented |
| **Driver contract** (`src/robot.rs`) | The goal protocol between `Runner` and any backend (`start -> id`, `goal(id, wait)`, `cancel_goal(id)`, `alive()`, plus read-only perception). Currently typed around G1-D primitives (`move_ee`, `grip`, `drive`); planned to generalise once a second distinct robot family is integrated. | Implemented (G1-D typed) / Planned (generic) |
| **Backends & simulation layer** | Concrete implementations of the driver contract: built-in deterministic simulator (`src/sim/`, `--robot sim`), Isaac Sim launcher (`src/robot.rs`), Unitree DDS (`src/dds/`), vision wrapper (`src/seeing.rs`, `src/vision.rs`), stdio JSONL external drivers (`src/ext.rs`, `--robot ext`, Python stdlib reference driver and Universal Robots `ur_rtde` driver verified on URSim), and the driver conformance suite (`src/conformance.rs`). Planned: native FFI industrial SDKs. | Implemented (built-in sim, Isaac, DDS, vision, conformance, external stdio JSONL + URSim) / Planned (native industrial FFI) |

---

## 2. Invariants

These are hard runtime assertions, not guidelines. Tests and the conformance suite verify them directly.

### Session, model and credentials (Implemented)
- **Whole-batch validation:** If any tool call in a model reply is malformed, unknown, has unknown fields, includes more than one motion, or combines `hold` with a motion, **nothing in that reply runs**. Truncated (`finish_reason` other than `stop` / `tool_calls`) or errored replies are rejected as a whole.
- **Epoch isolation:** Any new person utterance or voice onset increments the epoch and aborts the in-flight model turn. Nothing requested in an older epoch can start.
- **Human-only approval:** Every motion requires a fresh 4-digit code typed on the controlling terminal (`/dev/tty`), after draining pre-typed input. Pipes, stdin, scripts and the model cannot approve. Without a TTY every motion is refused unless `--no-approval` is explicitly passed.
- **Credential boundaries:** API keys and credential headers (`Authorization`, `X-Api-Key`, `*-token`, etc.) are sent only over HTTPS or loopback HTTP, never logged, and loopback model endpoints bypass environment proxies.

### Preemption, hold and failure lockout (Implemented)
- **Cancel by goal ID, never "all":** Stopping cancels the job's specific goal ID; an in-flight start command is cancelled by its returned ID before returning. A cancelled job sends nothing further.
- **Strict job serialisation:** A new job sends its first command only after the previous job and its stop task have fully exited (`tail`).
- **Unconfirmed stop locks out all motion:** If `cancel_goal` fails, times out, or a driver cannot confirm the hold/brake frame reached the bus, `Runner` marks itself `blocked` with that goal ID. Neither new starts nor already-queued jobs may issue any motion until `confirm()` sees the robot alive and that goal settled or cancelled. A subsequent robot-loss error must not erase a previously recorded unconfirmed goal ID.
- **Robot loss aborts without guessing:** If a command fails and `alive()` also fails, the job aborts, sends no further commands (not even cancel), and locks out motion until `confirm()` succeeds.
- **Explicit resume:** `resume` is refused on the same turn that stopped the task, refused after any unrelated speech or other motion, refused for relative `drive` plans, and always goes through re-validation and approval.

### Drivers and physical boundaries (Implemented, except where marked Planned)
- **Loopback / simulator guards:** The launcher client only connects to loopback HTTP and restricts calls to an explicit allowlist (`PERCEPTION_TOOLS` for DDS cannot move anything). The DDS driver refuses anything other than domain 1 on `lo` in `v0.2`.
- **Mutual exclusion and braking:** Arms/grippers and mobile base never run simultaneously; every end of a base drive brakes to zero velocity, and arm/gripper starts wait for the DDS brake window to finish.
- **Conflict yield (DDS):** Another writer on `rt/lowcmd` stops commanding immediately; another writer on `rt/cmd_vel_no_limit` stops driving and clears any active brake so the driver never fights another sender.
- **Deadman switch (Implemented, external drivers):** An external driver must stop and hold the device on its own if no heartbeat arrives from the runtime within `deadman_ms` or if `stdin` hits `EOF`, mirroring the `0.5 s` robot-time cap on launcher base segments.

---

## 3. Driver Contract, Simulation Layer and External Protocol

### Current goal contract (Implemented)
Everything in `Runner` depends only on a small goal lifecycle:
1. Starting a motion returns an opaque `goal_id` immediately.
2. `goal(id, wait)` polls until a final status (`succeeded`, `canceled`, `aborted`, `preempted`).
3. `cancel_goal(id)` freezes/brakes the motion and returns `Ok(status)` **only after hold/brake is confirmed**; failure or ambiguity returns `Err`.
4. `alive()` checks whether the robot or simulator is still responsive.

### Generic command & resource contract (Planned)
Once a second distinct robot family is integrated alongside G1-D, the robot-specific methods (`move_ee`, `grip`, `drive`) will consolidate behind a capability-driven contract:
- `capabilities()` declares supported commands, parameter schemas, and resource locks (for example, `drive` claims `{base}` and requires `{arm.*}` idle; `move_ee(arm)` claims `{arm.<side>}`).
- `start(command, args) -> goal_id` dispatches validated commands, with resource mutual exclusion derived from the declared locks rather than hand-coded per driver.

This generalisation is intentionally deferred until the second backend exists so the contract reflects real requirements from both robots.

### First-class simulation layer and conformance suite
Simulation serves two roles on the exact same driver contract:
1. **Built-in deterministic simulator (Implemented, `--robot sim`):** Pure Rust, no GPU, modelling kinematic arm speed limits, box objects with grasp checks, and a planar base with measured delay and deceleration (`0.14 s`, `1.2 m/s²` from G1-D sysid), with a manually stepped clock for deterministic tests and fault injection. No contact physics, joints or cameras. Every CI run replays 8 interrupts on it with a scripted model; that checks runtime semantics only, not a model. The full matrix with real models still runs in Isaac Sim (about 2.5 h on a GPU host).
2. **High-fidelity physics / vendor simulators:** Isaac Sim (Implemented), Universal Robots URSim via the external `ur_rtde` driver (Implemented, single-arm linear moves only; proprietary software governed by UR's own license terms), and MuJoCo (Planned) for vision, contact dynamics and sim-to-real verification.

**Driver conformance suite (Implemented, `src/conformance.rs`):** A backend-independent test suite, generic over any driver, meant to run identically against the built-in simulator, Isaac, DDS, external drivers and real hardware. Today it runs in `cargo test` against the built-in simulator (also with injected faults), a test fake, and the Python reference external driver, and applicable checks have run against URSim (`tests/ur_conformance.rs`, ignored by default); not yet against Isaac or DDS. It verifies: cancel does not return before hold confirmation; ambiguous state fails closed; robot loss stops all outgoing commands; braking/holding blocks conflicting starts; cancel-by-id never cancels another goal. A driver must pass this suite before it is permitted to drive real hardware.

### External driver protocol — stdio JSONL v1 (Implemented, `docs/driver-protocol.md`)
Sharing the cancellation-safe child-process JSONL transport (`src/stdio.rs`) with `ProcessDetector`, non-Rust drivers run as child processes (`--robot ext --driver-cmd '<cmd>'`, `src/ext.rs`) speaking newline-delimited JSON on stdin/stdout, with no listening socket required:

| Message | Direction | Purpose |
| --- | --- | --- |
| `hello` | driver → runtime (startup) | Declares protocol version (`1`), robot/driver identity, deadman timeout (`deadman_ms`) and advisory capabilities. |
| `move_ee`, `grip`, `drive` | runtime → driver | Start an asynchronous motion and return `{id, goal_id}` or `{id, error}` (unsupported ops return `unsupported: ...`; planned to consolidate behind `start(command, args)` in Step 4). |
| `goal` | runtime → driver | `{id, op: "goal", goal_id, wait_ms}` → `{id, status, message, pos_err_mm, result}` (unknown ID fails closed). |
| `cancel` | runtime → driver | `{id, op: "cancel", goal_id}` → `{id, status}` **only after the device confirms hold/brake**; otherwise `{id, error}`. |
| `alive` / heartbeat | runtime → driver | `{id, op: "alive"}` → `{id, ok: true}`; sent every `deadman_ms / 2` by an independent heartbeat task so the driver's deadman timer resets. |
| `find`, `state` | runtime → driver | Read-only object and pose/mode queries. |

Every request carries a monotonically increasing `id` echoed by the answer so cancelled waits never misread a late reply, and torn writes recover with a trailing newline and id-less error. Native high-rate C/C++ industrial SDKs (such as Unitree DDS, `libfranka`, or EtherCAT controllers) continue to use direct Rust FFI where bounded jitter matters.

First industrial integration (Implemented on URSim, `docs/ur.md`): **Universal Robots via URSim** (`universalrobots/ursim_e-series:5.15`, CPU-only Docker, proprietary software governed by UR's own license terms, driven via `tools/drivers/ur_rtde_driver.py` using `moveL` and confirmed `stopL`; single-arm linear moves only, never run on a physical UR arm). Concrete contract mismatches observed between G1-D and UR are recorded in `docs/ur.md` §6 as input for Step 4.

---

## 4. Pack Boundary

| Belongs in **Core** | Belongs in a **Pack** (e.g. `src/pack/g1d_supermarket`) |
| --- | --- |
| Full-duplex `Session`, `Runner`, `Approver`, JSONL `Log` | Robot-specific tool schemas (`pick`, `reach`, `home`, `grip`, `drive`) |
| Batch parsing, epoch isolation, cancel/hold/blocked/resume state machine | System prompt (`system.md`) and task instructions |
| Model driver trait and OpenAI-compatible `Chat` driver | Multi-step skill recipes, workspace bounds (`WORKSPACE`), object geometry |
| Generic evaluation harness and driver conformance suite | Task-specific eval scenarios, reset hooks and success predicates |

The pack is a crate-internal module, not a separate crate; its extraction changed no behaviour and no test assertion.

---

## 5. Implementation Order

1. **Done: extract reference pack (`src/pack/g1d_supermarket`)** — move G1-D supermarket skills, prompt and tool definitions behind a pack boundary inside the crate; all existing tests pass unchanged.
2. **Done: built-in deterministic simulator + driver conformance suite** — conformance tests and a scripted `efferent-eval` run on every CI push in about a minute.
3. **Done: stdio JSONL external driver protocol + URSim driver** — `src/stdio.rs`, `src/ext.rs`, `tools/drivers/fake_arm.py`, `tools/drivers/ur_rtde_driver.py` and `docs/ur.md` prove a second robot family and industrial protocol end-to-end on URSim (including deadman timeout and confirmed `stopL`).
4. **Planned: generalise the driver contract** — unify command dispatch and resource locks using concrete requirements from both G1-D and UR.

---

## 6. Non-Goals

- **No safety certification:** Efferent is research software, not an IEC 61508 / ISO 10218 safety controller. Hardware e-stops and certified safety PLCs remain mandatory on real robots.
- **Not a general robotics OS:** Efferent does not replace ROS 2, DDS middleware, or vendor motion controllers; it sits between AI models and those drivers.
- **No built-in motion planning or collision avoidance in core:** Trajectory generation and collision checking belong in robot drivers or dedicated planners; core enforces plan validation, preemption and hold semantics.
- **No dry-run mode:** Verification uses real simulation backends on the same driver contract, not a separate mock/dry-run flag that diverges from execution.
- **No speculative abstractions:** Do not add trait hooks for unbuilt models (realtime audio, VLA) or unbuilt industrial buses (OPC UA, PLC) until a concrete integration needs them.
