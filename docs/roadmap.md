# Roadmap

This roadmap tracks planned work after **v0.3.0** across five tracks: **Full-Duplex Runtime**, **Simulation**, **Benchmark**, **Sim2Real**, and **Hardware SDKs & Packs**.

> **Baseline (`v0.3.0`):** Efferent has completed its core architecture foundation (reference pack extraction, built-in deterministic simulator + CI conformance/eval, stdio JSONL external driver + URSim verification, and the generic `Driver` contract in `src/driver.rs`). Today Efferent has only run in simulation (Unitree G1-D and URSim single-arm linear moves) and has not run on real hardware. See [architecture.md](architecture.md) for current invariants and non-goals.

**Design rules for every item below:**
- **Abstractions follow real users.** Do not add trait hooks for unbuilt models, protocols, or hardware ahead of a concrete integration.
- **No dry-run flags.** Verify new features against a real simulator backend (`--robot sim`, URSim, MuJoCo, Isaac) on the same `Driver` contract.
- **Conformance gates hardware.** Every driver must pass `src/conformance.rs` (including deadman stop for external drivers) before driving physical hardware.

---

## 1. Full-Duplex Runtime

**Baseline (`v0.3.0`):** Hardware-independent `Session` + `Runner` with epoch isolation, cancel-by-ID, confirmed-hold lockout (`blocked`), strict `tail` serialisation, explicit `resume`, whole-batch validation, `/dev/tty` 4-digit approval, OpenAI-compatible `Chat` driver, and offline Chinese speech (`Silero VAD + Paraformer + MeloTTS`).

### v0.4 (Next)
- **Move core control tool schemas (`hold`, `resume`, `say`) into core.**
  - *Scope:* Today each `Pack::tools()` supplies the JSON schemas for `hold`, `resume` and `say` even though `ToolCall` already owns them in core. Move those schemas into core when the second pack (`pack/ur_arm`) lands, so packs only declare robot-specific reads and motions.
  - *Done when:* Both `g1d_supermarket` and `ur_arm` share core-provided `hold`/`resume`/`say` schemas without duplicating definitions, and existing G1-D tool schemas remain identical.
- **Second model driver (non-OpenAI chat / native API).**
  - *Scope:* Add a second `Model` implementation (e.g. Anthropic Messages or Gemini native API, or OpenAI Responses API) with the same drop-to-abandon cancellation contract and credential boundary rules (`HTTPS` or loopback only, no proxy on loopback).
  - *Done when:* Unit tests verify drop-cancellation, credential guardrails, and batch parsing on the new driver; scripted demo runs on `--robot sim`.
- **Interruptible speech output and long observations.**
  - *Scope:* Ensure in-flight `say` playback and slow read-only observations (`look` / vision) abort promptly when a new utterance or voice onset increments the epoch.
  - *Done when:* Deterministic `current_thread` session tests verify zero stale speech output or observation carry-over after onset.

### v0.5 (Mid-term)
- **Realtime speech model driver.**
  - *Scope:* Integrate a bidirectional realtime audio model API (e.g. OpenAI Realtime or Gemini Live) behind `Model` (or a sibling audio-turn interface once requirements are concrete), replacing the 4-stage `VAD → ASR → LLM → TTS` pipeline with native barge-in and streaming audio + tool calls.
  - *Done when:* End-to-end barge-in audio replay test interrupts an active `--robot sim` motion and replans without text-only glue.
- **Live microphone support and acoustic echo cancellation (AEC).**
  - *Scope:* Replace text-only echo filtering with real AEC (e.g. WebRTC AEC3 / SpeexDSP) and add Linux + macOS live audio loopback tests.
  - *Done when:* Continuous robot speech playback does not trigger false voice-onset holds under live microphone capture.

### v0.6+ (Later)
- **Robot-initiated interrupts (proactive fault reporting).**
  - *Scope:* Wake the model automatically when a running motion hits a protective stop, force/torque limit, or lost visual target so the runtime and human can negotiate recovery.
- **VLA / low-level policy skill exploration.**
  - *Scope:* Treat a short-horizon VLA policy as a cancellable `Driver` command with explicit hold/timeout guarantees rather than changing core runner semantics ahead of time.

---

## 2. Simulation Layer

**Baseline (`v0.3.0`):** Four backends on `Driver`: built-in deterministic `--robot sim` (no GPU, kinematic, fault injection), Isaac Sim launcher (`--robot launcher`), Isaac Unitree DDS (`--robot dds`), and URSim via `--robot ext` (`ur_rtde_driver.py`).

### v0.4 (Next)
- **Run driver conformance suite on Isaac launcher and Unitree DDS.**
  - *Scope:* Add opt-in integration tests (`#[ignore]` by default, matching `tests/ur_conformance.rs`) running `conformance::run_driver_suite` against `IsaacLauncher` and `DdsRobot` in Isaac Sim.
  - *Done when:* Both backends pass all 6 non-fault checks (`unknown_goal_fails_closed`, `unsupported_command_fails_closed`, `cancel_confirms_hold`, `cancel_hold_drift`, `busy_or_braking_refuses_conflicts`, `cancel_by_id_does_not_affect_other_goals`) with recorded measurements.
- **URSim end-to-end interactive workspace.**
  - *Scope:* Pair `ur_rtde_driver.py` with a UR task pack so a user can run `efferent run --robot ext` against a CPU-only URSim Docker container (proprietary software governed by UR's own license terms) and exercise full model-driven move / interrupt / redirect / resume loops.
  - *Done when:* Scripted demo completes stop, redirect and resume on URSim with confirmed `stopL` and zero stale resends.
- **Configurable built-in simulator scenes.**
  - *Scope:* Allow `--robot sim` to load scene definitions and kinematic parameters (arm count, speeds, objects) from config rather than hardcoding the G1-D produce counter, so new packs can run fast deterministic CI tests without GPU.
  - *Done when:* At least two packs (`g1d_supermarket` and `ur_arm`) run deterministic manual-clock tests on `SimRobot`.

### v0.5 (Mid-term)
- **MuJoCo backend.**
  - *Scope:* Add an open-source, cross-platform MuJoCo backend (Rust FFI or stdio JSONL driver) providing contact dynamics, joint limits and offscreen camera rendering without requiring a heavy GPU workstation.
  - *Done when:* Passes `conformance::run_driver_suite` and runs a pick-and-interrupt scenario with physics contact and camera frames on a CPU host.
- **Root-cause and fix the Isaac `redirect @ lift` wrist jump.**
  - *Scope:* Reproduce and isolate why a contact change on the left hand induces a right-wrist yaw jump in Isaac Sim (see [docs/eval.md](eval.md)), cross-checking against MuJoCo and adding a regression check.
  - *Done when:* Root cause is documented and `redirect @ lift` no longer drops the lifted object in the 10-trial replay.

### v0.6+ (Later)
- **Standard multi-scenario simulation suite.**
  - *Scope:* Maintain three reproducible simulated environments on the same `Driver` contract: G1-D mobile manipulation, UR industrial benchtop manipulation, and dual-arm handover.

---

## 3. Benchmark

**Baseline (`v0.3.0`):** `efferent-eval` runs a 4-kind (`stop`, `cancel`, `redirect`, `resume`) × 4-phase interrupt matrix on G1-D supermarket with fixed Chinese text (Isaac recorded runs: DeepSeek V4.1 Flash 160 trials, Qwen4-35B-A3B 80 trials, DDS 12 trials; CI runs 8 scripted trials on `--robot sim`).

### v0.4 (Next)
- **Pack-generic evaluation harness + URSim interrupt benchmark.**
  - *Scope:* Decouple `efferent-eval` trial setup and verdict predicates from G1-D-only assumptions and add a URSim interrupt matrix measuring `hold_ms`, post-stop TCP drift, `stale_resends`, `replan_ms`, and task completion.
  - *Done when:* `efferent-eval` runs reproducible interrupt matrices on both G1-D (`sim`/Isaac) and UR (`sim`/URSim) with matching JSONL/Markdown summaries.
- **Paraphrase, multilingual, and negative-control utterance suite.**
  - *Scope:* Expand beyond 4 fixed Chinese sentences to include Chinese + English paraphrases, hesitations, and non-interrupt background chatter (which must not trigger false `hold` or unintended `resume`).
  - *Done when:* Evaluator reports false-interrupt rate and false-resume rate alongside existing metrics.

### v0.5 (Mid-term)
- **End-to-end speech interrupt benchmark.**
  - *Scope:* Replay recorded human and noisy WAV tracks (varying cadence, barge-in timing, speaker echo) and measure `speech_onset → hold_confirmed_ms` and recovery accuracy end-to-end.
  - *Done when:* Reproducible offline WAV benchmark runs unattended and produces latency percentiles (`p50`/`p90`) and false-barge-in counts.
- **Fault-handling model & runtime benchmark.**
  - *Scope:* Inject unconfirmed cancel, mid-motion driver loss, and protective stops during live model sessions to verify both runtime lockout invariants and honest model reporting (no silent retries or hallucinated completions).
  - *Done when:* Automated suite scores 100% lockout enforcement and checks model response honesty across all three fault classes.

### v0.6+ (Later)
- **Reproducible public benchmark bundle.**
  - *Scope:* Package `--robot sim`, URSim and MuJoCo evaluation profiles with pinned prompts, scoring scripts and result schemas so external contributors can publish comparable model/driver runs.

---

## 4. Sim2Real

**Baseline (`v0.3.0`):** Protocol-identical paths are built (Unitree DDS topics + teleimager ZMQ + camera vision; UR RTDE; external driver deadman switch), but **zero physical hardware runs** have been performed.

### v0.4 (Next — hardware pre-requisites)
- **Structured fault and recovery semantics** (open item from [docs/ur.md](ur.md) §6).
  - *Scope:* Distinguish recoverable controller faults (e.g. UR protective stop, joint torque stall) from fatal disconnects (e-stop, RTDE/DDS link loss) in `GoalState` / `alive()` error reporting, with an explicit operator-approved recovery path instead of silently retrying.
  - *Done when:* Tested against simulated protective-stop / fault states in both `SimRobot` and URSim without weakening fail-closed lockout.
- **Explicit hardware safety guardrails & pre-flight gate.**
  - *Scope:* Before lifting the DDS simulator-only lock (`domain 1`, `lo`), require explicit hardware opt-in flags, enforced conservative velocity/acceleration ceilings, workspace soft-limits, and mandatory pre-flight `conformance` verification.
  - *Done when:* Running without explicit hardware acknowledgement still fails closed; pre-flight checks verify deadman, cancel hold, and limits at low speed before enabling model turns.

### v0.5 (Mid-term — first physical robot)
- **First real-hardware bring-up (UR e-Series or Unitree G1-D).**
  - *UR path:* Connect `ur_rtde_driver.py` to a physical UR arm in Remote Control mode (capped at `≤ 0.1 m/s`), run `tests/ur_conformance.rs`, measure real `stopL` latency and drift, then run an approved interactive session.
  - *Unitree G1-D path:* Validate `rt/lowcmd` / `rt/lowstate` and teleimager ZMQ on physical hardware, recalibrate real camera extrinsics, and run vision-guided pick with human interrupt.
  - *Done when:* Published hardware report with measured hold latency, post-stop drift, deadman stop time, and raw logs — matching the honesty standard of `docs/dds.md` and `docs/ur.md`.
- **Real-camera vision robustness.**
  - *Scope:* Harden `src/seeing.rs` / `src/vision.rs` against real lighting, glare and motion blur (multi-frame consistency checks, confidence thresholds, explicit refusal on ambiguous detections).
  - *Done when:* Verified on recorded real camera frames without false positive grasps.

### v0.6+ (Later)
- **Sim-to-Real gap calibration.**
  - *Scope:* Measure latency, braking distance, overshoot and grasp success rate side by side in sim vs real hardware, and feed measured hardware parameters back into `SimRobot` and MuJoCo.

---

## 5. Hardware SDKs & Packs

**Baseline (`v0.3.0`):** Generic `Driver` trait (`src/driver.rs`) with two integration paths — native Rust FFI (Unitree CycloneDDS) and stdio JSONL v1 (`src/ext.rs`, `tools/drivers/fake_arm.py`, `tools/drivers/ur_rtde_driver.py`) — and one reference pack (`src/pack/g1d_supermarket`).

### v0.4 (Next)
- **Second official pack: `src/pack/ur_arm` + `--pack` CLI selection.**
  - *Scope:* Add `move_j` (joint-space motion), `home`, relative Cartesian offset moves, UR workspace/reach checks, tool schemas and system prompt for single-arm UR manipulation, plus `--pack g1d|ur` in `efferent run`.
  - *Done when:* `efferent run --pack ur --robot ext --driver-cmd '...ur_rtde_driver.py...'` passes `Pack::check_driver` and executes multi-step interrupted tasks on URSim; `--pack g1d` continues to reject UR upfront.
- **Optional UR gripper peripheral support.**
  - *Scope:* Add optional gripper flags to `ur_rtde_driver.py` (e.g. Tool Digital IO or Robotiq 2F-85) that dynamically append `grip` to `hello.capabilities.commands` only when configured.
  - *Done when:* Driver exposes `move_ee` alone by default and `move_ee` + `grip` when a gripper is enabled, verified by conformance and unit tests.
- **`efferent conformance` CLI subcommand & driver starter templates.**
  - *Scope:* Expose `src/conformance.rs` as `efferent conformance --driver-cmd '<cmd>'` so external SDK authors can self-test any stdio driver against the exact runtime invariants, accompanied by minimal Python and Rust starter templates under `tools/drivers/`.
  - *Done when:* Running `efferent conformance --driver-cmd 'python3 tools/drivers/fake_arm.py'` exits 0 and prints a structured pass/skip report; a deliberately broken driver exits non-zero.

### v0.5 (Mid-term)
- **Second industrial / research arm SDK.**
  - *Scope:* Integrate a second real arm family — e.g. Franka Research 3 / Panda (`libfranka` via native Rust FFI for 1 kHz real-time impedance/torque interrupts) or Kinova / xArm / Piper — chosen by whichever physical hardware is available for verification.
  - *Done when:* Passes `efferent conformance` (including real-time hold and fault checks) with measured latency numbers documented under `docs/`.
- **ROS 2 generic bridge driver (`tools/drivers/ros2_driver.py`).**
  - *Scope:* Map standard ROS 2 interfaces (`FollowJointTrajectory`, MoveIt action goals, `cmd_vel`, `JointState` / `TF`) onto stdio JSONL v1 with confirmed cancel and deadman watchdog.
  - *Done when:* Passes `efferent conformance` against a standard ROS 2 Gazebo/MoveIt simulation without modifying Efferent core.

### v0.6+ (Later)
- **Industrial fieldbus & PLC drivers (OPC UA / Modbus).**
  - *Scope:* Add read-only state and process-trigger external drivers for factory cells (conveyors, sensors, PLC interlocks) operating alongside motion arms, without compromising hard motion-stop invariants.

---

## Recommended v0.4 Focus

To maximise leverage before opening v0.5:
1. **`src/pack/ur_arm` + `--pack` selector + moving `hold`/`resume`/`say` schemas into core** — turns URSim from a driver conformance target into a full model-driven second robot family.
2. **`efferent conformance` CLI + URSim interrupt benchmark** — gives external hardware authors a self-test command and establishes dual-robot evaluation.
3. **Structured fault/recovery semantics + either Realtime Speech (with AEC) or MuJoCo / first real-hardware bring-up**, depending on hardware access.

---

## For Contributors

Good self-contained areas that do **not** require a GPU or physical robot (everything can be developed and tested on `--robot sim`, `fake_arm.py`, or CPU-only URSim Docker):
- `efferent conformance` CLI subcommand + external driver starter templates (`src/main.rs`, `src/conformance.rs`, `tools/drivers/`).
- `src/pack/ur_arm` + moving `hold`/`resume`/`say` tool schemas into core (`src/pack/`, `src/session.rs`).
- Second `Model` driver (`src/model.rs`, `src/cli.rs`).
- Paraphrase & negative-control utterances in `efferent-eval` (`src/eval/`).
- Configurable scenes for `SimRobot` (`src/sim/`).
- MuJoCo or ROS 2 stdio JSONL external driver (`tools/drivers/`).

Before opening a pull request:
1. Read [docs/architecture.md](architecture.md) and open an issue to align on scope before adding any new trait method or protocol field.
2. Keep changes minimal, deterministic (`current_thread` tests with gates/manual clock rather than flaky sleeps), and covered by tests that fail before the fix.
3. Pass `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, and `cargo test`.
