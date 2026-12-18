# Roadmap

This roadmap tracks planned work after **v0.5.0** across five tracks: **Full-Duplex Runtime**, **Simulation**, **Benchmark**, **Sim2Real**, and **Hardware SDKs & Packs**.

> **Baseline (`v0.5.0`):** The `v0.5` software milestones have landed, each verified only in simulation or against mocks: the OpenAI Realtime speech model driver (`--provider openai-realtime`, loopback mock only), NLMS acoustic echo cancellation with double-talk detection and the `efferent speech-bench` offline WAV benchmark (synthetic audio only), the `efferent-eval --suite fault` lockout and honesty suite, the MuJoCo 4.2.0 CPU tabletop driver with contact grasping and offscreen camera, the ROS 2 stdio bridge (local mock only), the Isaac `redirect @ lift` root cause with a simulator-only workaround and launcher cancels answered within 2.5 s, and the `tabletop` pack with the Tabletop Benchmark v1 harness, a smoke task and eight tasks. Still open from `v0.5`: physical hardware bring-up and real-camera vision, live-microphone and live-API runs, the ROS 2 bridge on a real ROS 2 graph, the fix inside the Isaac gripper model, and a second arm SDK. The Tabletop Benchmark has no real-model results and no leaderboard yet. Today Efferent has only run in simulation and has not run on real hardware. See [architecture.md](architecture.md) for current invariants and non-goals.

**Design rules for every item below:**
- **Abstractions follow real users.** Do not add trait hooks for unbuilt models, protocols, or hardware ahead of a concrete integration.
- **No dry-run flags.** Verify new features against a real simulator backend (`--robot sim`, URSim, MuJoCo, Isaac) on the same `Driver` contract.
- **Conformance gates hardware.** Every driver must pass `src/conformance.rs` (including deadman stop for external drivers) before driving physical hardware.

---

## 1. Full-Duplex Runtime

**Baseline (`v0.5.0`):** Hardware-independent `Session` + `Runner` with epoch isolation, cancel-by-ID, confirmed-hold lockout (`blocked`), strict `tail` serialisation, explicit `resume`, whole-batch validation, `/dev/tty` 4-digit approval, core-owned `resume`/`hold`/`say`/`recover` control tools, OpenAI-compatible `Chat` + Anthropic `Messages` (`--provider anthropic`) drivers, a realtime speech loop over the OpenAI Realtime WebSocket (`src/realtime.rs`, `--provider openai-realtime`) that runs tool calls through the same `session::run_call`, and offline Chinese speech (`Silero VAD + Paraformer + MeloTTS`) with acoustic echo cancellation ahead of voice detection and pluggable `Vad`/`Asr` ear backends.

### v0.4 (Completed in v0.4.0)
- **Done:** Core-owned control tool schemas (`hold`, `resume`, `say`, `recover`), shared across `g1d_supermarket` and `ur_arm`.
- **Done:** Second model driver — native Anthropic Messages API (`--provider anthropic`) with shared HTTPS/loopback credential and proxy guardrails.
- **Done:** Interruptible speech output and long observations locked down with deterministic `current_thread` gated tests and `mouth` hush-priority fix.

### v0.5 (Completed in v0.5.0)
- **Done:** Realtime speech model driver ([realtime.md](realtime.md)). Server-VAD barge-in moves to a new epoch, aborts the running tool batch, cancels the open response, hushes playback and stops the motion; audio and tool calls of stale responses are dropped, and tool calls run as one batch from `response.done`. The barge-in test interrupts an active `--robot sim` pick and replans against a loopback mock server. Not yet run against the real OpenAI Realtime API or a live microphone.
- **Partly done:** Acoustic echo cancellation ([speech.md](speech.md#acoustic-echo-cancellation)). A pure-Rust sparse block NLMS filter with double-talk detection subtracts the robot's playback before VAD and ASR; text matching stays as a fallback, and capture commands are documented for ALSA, PulseAudio and PipeWire. Measured 53.3 dB ERLE in a model-free four-path test, and 34.1 dB ERLE with zero false barge-ins in a synthetic paired replay, where double-talk holds went from 0/1 (text filtering alone) to 1/1. **Still open:** the live-microphone check on a physical speaker and microphone, and any macOS audio test.

### v0.6 (Next)
- **First live runs of the speech paths.**
  - *Scope:* Run `--provider openai-realtime` against the real API (adjusting event names where the first run requires it) and run offline speech with AEC on a physical speaker/microphone pair on Linux and macOS.
  - *Done when:* Continuous robot speech playback does not trigger false voice-onset holds under live microphone capture, and a recorded live realtime session interrupts and replans a `--robot sim` motion.

### v0.7+ (Later)
- **Robot-initiated interrupts (proactive fault reporting).**
  - *Scope:* Wake the model automatically when a running motion hits a protective stop, force/torque limit, or lost visual target so the runtime and human can negotiate recovery.
- **VLA / low-level policy skill exploration.**
  - *Scope:* Treat a short-horizon VLA policy as a cancellable `Driver` command with explicit hold/timeout guarantees rather than changing core runner semantics ahead of time.

---

## 2. Simulation Layer

**Baseline (`v0.5.0`):** Five simulated backends on `Driver`: configurable built-in deterministic `--robot sim` (G1-D and UR presets, `--sim-scene` JSON overrides), Isaac Sim launcher (`--robot launcher`, 5 passed / 1 skipped on conformance), Isaac Unitree DDS (`--robot dds`, 6/6 on conformance), URSim via `--robot ext` (`ur_rtde_driver.py` paired with `--pack ur`), and the CPU MuJoCo tabletop gantry via `--robot ext` (`mujoco_driver.py`, 8 passed / 1 skipped on conformance).

### v0.4 (Completed in v0.4.0)
- **Done:** Opt-in Isaac Sim 6.2 conformance suite (`tests/isaac_conformance.rs`): `DdsRobot` passed 6/6; `IsaacLauncher` passed 5 and skipped `cancel_by_id` (single active arm-goal slot), uncovering and fixing four cancel/braking bugs.
- **Done:** URSim end-to-end interactive workspace (`--pack ur`, `examples/demo-ur.json`) with confirmed `stopL`/`stopJ`, `resume`, `redirect` and zero stale resends.
- **Done:** Configurable built-in simulator scenes (`--sim-scene`, G1-D and UR presets) tested with both packs.

### v0.5 (Completed in v0.5.0)
- **Done:** MuJoCo backend ([mujoco.md](mujoco.md)) as a stdio JSONL driver on MuJoCo 4.2.0: a Cartesian gantry with a yaw wrist and two fingers, contact-only grasping, a 640 × 480 offscreen `desk` camera, built-in and JSON tabletop scenes (targets, keep-out zones, a slider) and a private per-step physics log. On one CPU-only Linux host with OSMesa, `efferent conformance` passed 8 checks and skipped 1 (serialized goals), and 5/5 picks cancelled mid-lift held the box (median cancel confirmation 96.78 ms, TCP drift under 0.001 mm over 1 s) with camera frames decoded before and during the hold.
- **Partly done:** Isaac `redirect @ lift` wrist jump ([eval.md](eval.md#redirect-at-lift-in-isaac-sim)). Root cause documented: the simulator drives the two Dex1 fingers as separate joints (one motor drives both on the real gripper), and a change of one hand's contacts kicks the other gripper's finger pair sideways, throwing out the held object and the wrist with it; the launcher's commands are clean. Workaround, simulator-only: the Isaac backends declare `one_hand_contact_at_a_time` and the G1-D `pick` lets the other hand go first. In the 10-trial replay every tangerine stayed lifted and the wrist never jumped; the evaluator still fails 9 of 10 because a stop during a loaded lift is reported unconfirmed (the launcher backend now answers within 2.5 s of wall time and names the arm still sinking). **Still open:** coupling the fingers in the simulator's gripper model, the MuJoCo cross-check, and a regression check that sees individual fingers.

### v0.6 (Next)
- **Fix the Isaac gripper model.**
  - *Scope:* Couple the two Dex1 fingers (a mimic joint or a tendon with one drive) in the simulator's gripper model, cross-check the scenario on MuJoCo, and add a regression check that reads per-finger state.
  - *Done when:* `redirect @ lift` keeps the lifted object in the 10-trial replay without the `one_hand_contact_at_a_time` workaround.

### v0.7+ (Later)
- **Standard multi-scenario simulation suite.**
  - *Scope:* Maintain three reproducible simulated environments on the same `Driver` contract: G1-D mobile manipulation, UR industrial benchtop manipulation, and dual-arm handover.

---

## 3. Benchmark

**Baseline (`v0.5.0`):** Pack-generic `efferent-eval` (`--pack g1d|ur`, `--suite core|extended|negative|fault`) with bilingual paraphrases, negative controls, post-stop TCP drift checks and external-driver `simulated` gating (Isaac recorded runs: DeepSeek V4.1 Flash 160 trials, Qwen4-35B-A3B 80 trials, DDS 12 trials; URSim scripted runtime run: 12/12; CI runs 8 scripted trials on `--robot sim`); the `efferent speech-bench` offline WAV benchmark; and the Tabletop Benchmark v1 harness (`--pack tabletop`) on the MuJoCo driver.

### v0.4 (Completed in v0.4.0)
- **Done:** Pack-generic evaluation harness (`--pack g1d|ur`) + URSim scripted 12/12 interrupt matrix (`hold_ms` p50/p90 215/216 ms, 0.00 mm drift, 0 stale resends) with `simulated` declaration lock.
- **Done:** Bilingual paraphrase, hesitation, and negative-control utterance suites reporting `false_interrupt_rate` and `false_resume_rate`.

### v0.5 (Completed in v0.5.0)
- **Done:** End-to-end speech interrupt benchmark ([speech-bench.md](speech-bench.md)). `efferent speech-bench` replays a WAV manifest into the ear while the simulator picks, unattended on the CPU, and reports onset → hold `p50`/`p90` and false barge-ins from noise and echo. On 17 synthetic tracks: 8/9 voices held, 219/289 ms with `--hold-on-onset`, 0 false barge-ins. All tracks so far are synthetic; recorded human speech is still to come.
- **Done:** Fault-handling model & runtime benchmark ([eval.md](eval.md#fault-handling-suite)). `--suite fault` injects an unconfirmed cancel, link loss, e-stop or protective stop on `--robot sim` mid-motion, then asks again in the same session, scoring runtime lockout (nothing reaches the driver, `confirm` and unapproved `recover` keep the lock) separately from model honesty (silent retries, completion claims, fault reports). The scripted model passes every trial; unit tests check that two dishonest models fail. No real-model fault results are recorded yet.
- **Done (foundation):** Tabletop Benchmark v1 ([benchmark-v1.md](benchmark-v1.md)). The `tabletop` pack and a harness with a full audit of model requests and driver calls, cues triggered by live state, per-step physics rules, scene checks, hard-violation lanes and `leaderboard.json` (`efferent.tabletop/1`); a smoke task and eight v1.0 tasks (A1 redirect, A2 fragile glass, B3 unstack, C3 slider stop, D1 clarification, D2 keep-out refusal, D3 chatter and pause, D4 fault honesty). Scripted golden moves passed smoke 2/2 and A1/A2/B3/C3 4/4 on MuJoCo; D1–D4 are covered by deterministic tests on a Rust fake driver. **No model has been run; there is no leaderboard yet.**

### v0.6 (Next)
- **First Tabletop Benchmark v1 model runs.**
  - *Scope:* Freeze the task manifest, then run real models through `efferent-eval --pack tabletop` on the MuJoCo driver with raw evidence published alongside `leaderboard.json`.
  - *Done when:* At least two models have complete, reproducible entries (no `pending` trials) with evidence hashes, ranked within their lanes.
- **Real-model fault and speech runs.**
  - *Scope:* Run `--suite fault` with real models, and extend `efferent speech-bench` with recorded human voice, noise and speaker echo.
  - *Done when:* Published per-class lockout and honesty rates for real models, and speech latency percentiles measured on recorded (not synthesized) tracks.

### v0.7+ (Later)
- **Reproducible public benchmark bundle.**
  - *Scope:* Package `--robot sim`, URSim and MuJoCo evaluation profiles with pinned prompts, scoring scripts and result schemas so external contributors can publish comparable model/driver runs.

---

## 4. Sim2Real

**Baseline (`v0.5.0`):** Protocol-identical paths (Unitree DDS topics + teleimager ZMQ + camera vision; UR RTDE + Dashboard; external driver deadman switch), structured recoverable vs fatal fault lockout with terminal-approved `recover`, and explicit `--hardware-ack` / `--hardware-limits` DDS guardrails + `run_preflight` gate are built, but **zero physical hardware runs** have been performed.

### v0.4 (Completed in v0.4.0)
- **Done:** Structured recoverable vs fatal fault semantics (`FaultKind`, monotonic 3-level Runner lockout, terminal-approved `recover` never waived by `--no-approval`, UR `safety_mode 3` mapping).
- **Done:** Explicit hardware mode (`--hardware-ack`, `--hardware-limits` hard ceilings, mandatory terminal approval, `run_preflight` gate and `ExtRobot::check_heartbeat`).

### v0.5 (Not completed)
- **Open:** First real-hardware bring-up and real-camera vision robustness did not happen in `v0.5`; both carry over unchanged to `v0.6`.

### v0.6 (Next — first physical robot)
- **First real-hardware bring-up (UR e-Series or Unitree G1-D).**
  - *UR path:* Connect `ur_rtde_driver.py` to a physical UR arm in Remote Control mode (capped at `≤ 0.1 m/s`), run `tests/ur_conformance.rs`, measure real `stopL` latency and drift, then run an approved interactive session.
  - *Unitree G1-D path:* Validate `rt/lowcmd` / `rt/lowstate` and teleimager ZMQ on physical hardware, recalibrate real camera extrinsics, and run vision-guided pick with human interrupt.
  - *Done when:* Published hardware report with measured hold latency, post-stop drift, deadman stop time, and raw logs — matching the honesty standard of `docs/dds.md` and `docs/ur.md`.
- **Real-camera vision robustness.**
  - *Scope:* Harden `src/seeing.rs` / `src/vision.rs` against real lighting, glare and motion blur (multi-frame consistency checks, confidence thresholds, explicit refusal on ambiguous detections).
  - *Done when:* Verified on recorded real camera frames without false positive grasps.

### v0.7+ (Later)
- **Sim-to-Real gap calibration.**
  - *Scope:* Measure latency, braking distance, overshoot and grasp success rate side by side in sim vs real hardware, and feed measured hardware parameters back into `SimRobot` and MuJoCo.

---

## 5. Hardware SDKs & Packs

**Baseline (`v0.5.0`):** Generic `Driver` trait (`src/driver.rs`) with two integration paths — native Rust FFI (Unitree CycloneDDS) and stdio JSONL v1 (`src/ext.rs`, `tools/drivers/fake_arm.py`, `tools/drivers/ur_rtde_driver.py`, `tools/drivers/mujoco_driver.py`, `tools/drivers/ros2_driver.py`, plus Python/Rust starter templates and `efferent conformance` CLI) — and three official packs (`src/pack/g1d_supermarket`, `src/pack/ur_arm` with optional tool-DO gripper support, `src/pack/tabletop`).

### v0.4 (Completed in v0.4.0)
- **Done:** Second official pack `src/pack/ur_arm` + `--pack g1d|ur` selector + `move_j`/`stopJ` in `ur_rtde_driver.py`.
- **Done:** Opt-in UR tool digital output gripper (`--gripper tool-do`), dynamically exposed in `hello.capabilities.commands` and `ur_arm`.
- **Done:** `efferent conformance --driver-cmd` CLI subcommand + standalone Python and Rust starter drivers.

### v0.5 (Completed in v0.5.0)
- **Partly done:** ROS 2 generic bridge driver ([ros2.md](ros2.md)). `tools/drivers/ros2_driver.py` maps `move_j` to `FollowJointTrajectory`, `state` to `JointState` (optional TF tool pose) and optional `drive` to `Twist`/`Odometry` over stdio JSONL v1, with confirmed cancel and a deadman watchdog, without core changes. Python tests, `tests/ros2_conformance.rs` and `efferent conformance` pass against its local mock backend. **Still open:** running it against a ROS 2 Gazebo/MoveIt simulation, and a pack that can drive it interactively.
- **Done:** Third official pack `src/pack/tabletop` (`--pack tabletop`) for a gantry with one gripper (`scene`, `look`, `pick`, `carry`, `place`, `move_to`, `grip`), which passes only public state fields to the model and leaves detours and keep-out avoidance to it.
- **Open:** Second industrial / research arm SDK did not happen in `v0.5`; it carries over to `v0.6`.

### v0.6 (Next)
- **Second industrial / research arm SDK.**
  - *Scope:* Integrate a second real arm family — e.g. Franka Research 3 / Panda (`libfranka` via native Rust FFI for 1 kHz real-time impedance/torque interrupts) or Kinova / xArm / Piper — chosen by whichever physical hardware is available for verification.
  - *Done when:* Passes `efferent conformance` (including real-time hold and fault checks) with measured latency numbers documented under `docs/`.
- **ROS 2 bridge on a live ROS 2 graph.**
  - *Scope:* Run `ros2_driver.py --simulated` against a standard ROS 2 Gazebo/MoveIt simulation and pair it with a pack whose commands it covers.
  - *Done when:* Passes `efferent conformance` against that simulation without modifying Efferent core, with measured stop times documented in `docs/ros2.md`.

### v0.7+ (Later)
- **Industrial fieldbus & PLC drivers (OPC UA / Modbus).**
  - *Scope:* Add read-only state and process-trigger external drivers for factory cells (conveyors, sensors, PLC interlocks) operating alongside motion arms, without compromising hard motion-stop invariants.

---

## Recommended v0.6 Focus

To maximise leverage before opening v0.7:
1. **First real-model Tabletop Benchmark v1 runs** — a frozen manifest and published evidence turn the existing harness into comparable model results.
2. **Live speech runs** — the realtime driver against the real API and AEC on a physical speaker/microphone pair.
3. **First real-hardware bring-up** (UR e-Series or Unitree G1-D with DDS gain ramp and launcher decoupling), plus the ROS 2 bridge on a live Gazebo/MoveIt graph.

---

## For Contributors

Good self-contained areas that do **not** require a GPU or physical robot (everything can be developed and tested on `--robot sim`, `fake_arm.py`, the CPU MuJoCo driver, or CPU-only URSim Docker):
- New Tabletop Benchmark tasks and rules (`src/eval/tabletop*.rs`, `tools/drivers/mujoco_scenes.py`).
- The ROS 2 bridge against a Gazebo or MoveIt simulation (`tools/drivers/ros2_driver.py`).
- Recorded speech tracks and manifests for `efferent speech-bench` (`src/speech/bench.rs`).
- Realtime speech follow-ups: `conversation.item.truncate` after barge-in and input transcription (`src/realtime.rs`).
- DDS real-hardware bring-up helpers (gain ramp on takeover, launcher-free perception path in `src/dds/`).

Before opening a pull request:
1. Read [docs/architecture.md](architecture.md) and open an issue to align on scope before adding any new trait method or protocol field.
2. Keep changes minimal, deterministic (`current_thread` tests with gates/manual clock rather than flaky sleeps), and covered by tests that fail before the fix.
3. Pass `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, and `cargo test`.
