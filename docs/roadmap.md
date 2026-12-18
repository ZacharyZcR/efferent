# Roadmap

This roadmap tracks planned work after **v0.4.0** across five tracks: **Full-Duplex Runtime**, **Simulation**, **Benchmark**, **Sim2Real**, and **Hardware SDKs & Packs**.

> **Baseline (`v0.4.0`):** All `v0.4` milestones across the five tracks have landed: core-owned `resume`/`hold`/`say`/`recover` control tools, Anthropic Messages model driver (`--provider anthropic`), interruptible speech/observation tests and `mouth` hush-priority fix, configurable `--robot sim` scenes (G1-D + UR presets), `src/pack/ur_arm` (`--pack g1d|ur`), `move_j` + optional tool-DO gripper in `ur_rtde_driver.py`, `efferent conformance` CLI + Python/Rust starter drivers, structured recoverable vs fatal fault lockout with terminal-approved `recover`, `--hardware-ack` DDS guardrails and `run_preflight` gate, pack-generic `efferent-eval` (bilingual paraphrase/negative-control suites and URSim 12/12 scripted benchmark), and opt-in Isaac Sim 6.2 conformance runs (`IsaacLauncher` 5 passed / 1 skipped; `DdsRobot` 6/6 passed). Today Efferent has only run in simulation and has not run on real hardware. See [architecture.md](architecture.md) for current invariants and non-goals.

**Design rules for every item below:**
- **Abstractions follow real users.** Do not add trait hooks for unbuilt models, protocols, or hardware ahead of a concrete integration.
- **No dry-run flags.** Verify new features against a real simulator backend (`--robot sim`, URSim, MuJoCo, Isaac) on the same `Driver` contract.
- **Conformance gates hardware.** Every driver must pass `src/conformance.rs` (including deadman stop for external drivers) before driving physical hardware.

---

## 1. Full-Duplex Runtime

**Baseline (`v0.4.0`):** Hardware-independent `Session` + `Runner` with epoch isolation, cancel-by-ID, confirmed-hold lockout (`blocked`), strict `tail` serialisation, explicit `resume`, whole-batch validation, `/dev/tty` 4-digit approval, core-owned `resume`/`hold`/`say`/`recover` control tools, OpenAI-compatible `Chat` + Anthropic `Messages` (`--provider anthropic`) drivers, interruptible slow observations and prioritised mouth `Hush`, and offline Chinese speech (`Silero VAD + Paraformer + MeloTTS`).

### v0.4 (Completed in v0.4.0)
- **Done:** Core-owned control tool schemas (`hold`, `resume`, `say`, `recover`), shared across `g1d_supermarket` and `ur_arm`.
- **Done:** Second model driver — native Anthropic Messages API (`--provider anthropic`) with shared HTTPS/loopback credential and proxy guardrails.
- **Done:** Interruptible speech output and long observations locked down with deterministic `current_thread` gated tests and `mouth` hush-priority fix.

### v0.5 (Next)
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

**Baseline (`v0.4.0`):** Four backends on `Driver`: configurable built-in deterministic `--robot sim` (G1-D and UR presets, `--sim-scene` JSON overrides), Isaac Sim launcher (`--robot launcher`, 5 passed / 1 skipped on conformance), Isaac Unitree DDS (`--robot dds`, 6/6 on conformance), and URSim via `--robot ext` (`ur_rtde_driver.py` paired with `--pack ur`).

### v0.4 (Completed in v0.4.0)
- **Done:** Opt-in Isaac Sim 6.2 conformance suite (`tests/isaac_conformance.rs`): `DdsRobot` passed 6/6; `IsaacLauncher` passed 5 and skipped `cancel_by_id` (single active arm-goal slot), uncovering and fixing four cancel/braking bugs.
- **Done:** URSim end-to-end interactive workspace (`--pack ur`, `examples/demo-ur.json`) with confirmed `stopL`/`stopJ`, `resume`, `redirect` and zero stale resends.
- **Done:** Configurable built-in simulator scenes (`--sim-scene`, G1-D and UR presets) tested with both packs.

### v0.5 (Next)
- **MuJoCo backend.**
  - *Scope:* Add an open-source, cross-platform MuJoCo backend (Rust FFI or stdio JSONL driver) providing contact dynamics, joint limits and offscreen camera rendering without requiring a heavy GPU workstation.
  - *Done when:* Passes `conformance::run_driver_suite` and runs a pick-and-interrupt scenario with physics contact and camera frames on a CPU host.
- **Root-cause and fix the Isaac `redirect @ lift` wrist jump.**
  - *Scope:* Reproduce and isolate why a contact change on the left hand induces a right-wrist yaw jump in Isaac Sim (see [docs/eval.md](eval.md)), cross-checking against MuJoCo and adding a regression check.
  - *Done when:* Root cause is documented and `redirect @ lift` no longer drops the lifted object in the 10-trial replay.
  - *Status:* Root cause found and documented ([eval.md](eval.md#redirect-at-lift-in-isaac-sim)): in the simulator the two Dex1 fingers are separately driven joints (one motor drives both on the real gripper), and a change of one hand's contacts kicks the other gripper's finger pair sideways at its velocity limit, throwing out the held object and the wrist with it; the launcher's commands are clean. In the 10-trial `redirect @ lift` replay (scripted model, launcher backend) every tangerine stayed lifted and the right wrist never jumped (the evaluator still fails 9 of them for a different reason: an arm stopped while it lifts an object sinks for about 0.9 s of robot time, which at this simulator speed is longer than the launcher backend may wait before it answers a stop, so it reports the stop unconfirmed). This comes from a simulator-only workaround, not from fixing the simulator: the Isaac backends declare `one_hand_contact_at_a_time` and the G1-D `pick` lets the other hand go before it grasps. Still open: coupling the fingers in the simulator's gripper model, the MuJoCo cross-check, and a regression check that sees individual fingers (the backends' `state` does not report them).

### v0.6+ (Later)
- **Standard multi-scenario simulation suite.**
  - *Scope:* Maintain three reproducible simulated environments on the same `Driver` contract: G1-D mobile manipulation, UR industrial benchtop manipulation, and dual-arm handover.

---

## 3. Benchmark

**Baseline (`v0.4.0`):** Pack-generic `efferent-eval` (`--pack g1d|ur`, `--suite core|extended|negative`) runs G1-D and UR interrupt matrices with bilingual paraphrases, negative controls (`false_interrupt_rate`, `false_resume_rate`), post-stop TCP drift checks, and external-driver `simulated` gating (Isaac recorded runs: DeepSeek V4.1 Flash 160 trials, Qwen4-35B-A3B 80 trials, DDS 12 trials; URSim scripted runtime run: 12/12; CI runs 8 scripted trials on `--robot sim`).

### v0.4 (Completed in v0.4.0)
- **Done:** Pack-generic evaluation harness (`--pack g1d|ur`) + URSim scripted 12/12 interrupt matrix (`hold_ms` p50/p90 215/216 ms, 0.00 mm drift, 0 stale resends) with `simulated` declaration lock.
- **Done:** Bilingual paraphrase, hesitation, and negative-control utterance suites reporting `false_interrupt_rate` and `false_resume_rate`.

### v0.5 (Next)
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

**Baseline (`v0.4.0`):** Protocol-identical paths (Unitree DDS topics + teleimager ZMQ + camera vision; UR RTDE + Dashboard; external driver deadman switch), structured recoverable vs fatal fault lockout with terminal-approved `recover`, and explicit `--hardware-ack` / `--hardware-limits` DDS guardrails + `run_preflight` gate are built, but **zero physical hardware runs** have been performed.

### v0.4 (Completed in v0.4.0)
- **Done:** Structured recoverable vs fatal fault semantics (`FaultKind`, monotonic 3-level Runner lockout, terminal-approved `recover` never waived by `--no-approval`, UR `safety_mode 3` mapping).
- **Done:** Explicit hardware mode (`--hardware-ack`, `--hardware-limits` hard ceilings, mandatory terminal approval, `run_preflight` gate and `ExtRobot::check_heartbeat`).

### v0.5 (Next — first physical robot)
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

**Baseline (`v0.4.0`):** Generic `Driver` trait (`src/driver.rs`) with two integration paths — native Rust FFI (Unitree CycloneDDS) and stdio JSONL v1 (`src/ext.rs`, `tools/drivers/fake_arm.py`, `tools/drivers/ur_rtde_driver.py`, plus Python/Rust starter templates and `efferent conformance` CLI) — and two official packs (`src/pack/g1d_supermarket`, `src/pack/ur_arm` with optional tool-DO gripper support).

### v0.4 (Completed in v0.4.0)
- **Done:** Second official pack `src/pack/ur_arm` + `--pack g1d|ur` selector + `move_j`/`stopJ` in `ur_rtde_driver.py`.
- **Done:** Opt-in UR tool digital output gripper (`--gripper tool-do`), dynamically exposed in `hello.capabilities.commands` and `ur_arm`.
- **Done:** `efferent conformance --driver-cmd` CLI subcommand + standalone Python and Rust starter drivers.

### v0.5 (Next)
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

## Recommended v0.5 Focus

To maximise leverage before opening v0.6:
1. **MuJoCo physics + offscreen camera driver & ROS 2 generic bridge** — adds open-source contact physics without GPU requirements and standard ROS 2 integration with zero core changes.
2. **Fault-handling & offline WAV speech interrupt benchmarks** — scores 100% lockout enforcement, model response honesty, and end-to-end speech onset-to-hold latency reproducibly.
3. **Realtime speech model + live-mic AEC, Isaac `redirect @ lift` wrist-jump root cause, and first real-hardware bring-up** (UR e-Series or Unitree G1-D with DDS gain ramp and launcher decoupling).

---

## For Contributors

Good self-contained areas that do **not** require a GPU or physical robot (everything can be developed and tested on `--robot sim`, `fake_arm.py`, or CPU-only URSim Docker):
- MuJoCo or ROS 2 stdio JSONL external drivers (`tools/drivers/`).
- Fault-handling model & runtime benchmark (`src/eval/`).
- Offline WAV speech interrupt benchmark & acoustic echo cancellation (`src/speech/`).
- Realtime speech model driver (`src/model.rs`, `src/speech/`).
- DDS real-hardware bring-up helpers (gain ramp on takeover, launcher-free perception path in `src/dds/`).

Before opening a pull request:
1. Read [docs/architecture.md](architecture.md) and open an issue to align on scope before adding any new trait method or protocol field.
2. Keep changes minimal, deterministic (`current_thread` tests with gates/manual clock rather than flaky sleeps), and covered by tests that fail before the fix.
3. Pass `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, and `cargo test`.
