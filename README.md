# Efferent

**An open runtime between AI models and robots: one interface for simulation and real hardware, and every motion can be interrupted.**

[中文](README.zh-CN.md)

> **Status: early.** A Python prototype runs end to end in simulation. The Rust runtime described below is not written yet. See [Status](#status).

## What it is

Efferent sits between a model that listens, looks and talks, and the hardware that moves:

```
  AI drivers                    Efferent runtime                     Robot drivers
 ─────────────          ─────────────────────────────────        ─────────────────────
  realtime voice  ──▶    skills as preemptible jobs        ──▶     Unitree (DDS)
  vision LLM      ◀──    progress stream back to the model  ◀──    Isaac Sim / Isaac Lab
  your own policy        safety gate: approve, stop, hold          more SDKs (planned)
```

- **No lock-in on either side.** Models and robot SDKs are drivers. The runtime does not assume a vendor, a model, or a simulator.
- **The simulator is a backend, not the product.** Isaac Sim is the first backend. The same skill code is meant to run against the real robot by changing configuration, not code.
- **Full duplex.** A person can interrupt while the robot moves (typed in the prototype; realtime speech is planned). The robot does not wait for its turn to finish before it listens.
- **Interrupt means hold.** When a person interrupts, the current motion is cancelled and the robot holds its pose. It does not just stop sending commands, and it never resends a target that was cancelled.
- **Safety is part of the interface.** Preemptible skills, per-action approval and a stop that always wins are first-class concepts, not add-ons.

## What we have measured

One run, in simulation. It is evidence that the loop works, not a benchmark.

| | |
|---|---|
| Setup | `unitree_sim_isaaclab` task `Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint` (Unitree G1-D with Dex1 grippers), Isaac Sim 6.2 + Isaac Lab 3.0, about 0.33× real time. The runtime reached the simulator over an SSH tunnel. |
| Model | DeepSeek V4.1 Flash; a text-only turn takes 0.5–0.8 s, a turn with a camera image about 2.2 s |
| Script | "Bring me an apple." Then, while the left arm is reaching: "No, the tangerine, not the apple." |
| Input | The interrupt was delivered as text. Speech recognition and end-of-speech detection are not included in these times. |
| Interrupt → hold confirmed | 130 ms: from the text reaching the runtime to the simulator confirming the arm goal was cancelled and the arms switched to hold. Not the time until the arm is physically still. |
| Interrupt → new plan executing | 0.88 s: from the text reaching the runtime to the new pick job starting. Includes one model turn (0.74 s). |
| Result | Right arm picked the tangerine. Grasp confirmed by gripper reading and by ground-truth object height. |

A recording of this run will be added. Times are wall clock; arm motion itself runs at simulation speed.

## How it works

Three loops, each with one job:

1. **Slow loop: the model.** Sees camera frames and speech, calls skills, talks back. A model turn can be abandoned at any time.
2. **Middle loop: skills.** A skill is a validated plan that runs as a background job. It reports progress while it runs and can be preempted.
3. **Fast loop: the robot driver.** Turns goals into commands and owns "hold".

When the person speaks during motion, the order is fixed:

1. Abandon the current model turn, so it cannot issue a stale action.
2. Cancel the running goal. The robot holds.
3. Give the model what was said and what the robot was doing, and let it plan again.

Rules the prototype already follows, and the Rust runtime will enforce:

- Validate a whole plan before the first command is sent.
- After every wait, check for cancellation before sending the next command.
- A new job starts only after the cancelled one has fully exited, so a late command from the old job cannot preempt the new one.

Rules the Rust runtime will add:

- Approval comes from a channel the model cannot write to.

## Status

| Part | State |
|---|---|
| Full-duplex loop (abandon → hold → replan) | Prototype, Python, simulation only |
| Preemptible pick skill with progress | Prototype, Python, simulation only |
| Isaac Sim backend (`unitree_sim_isaaclab`) | Prototype, through its HTTP launcher |
| Rust runtime core | Planned |
| Driver interface (AI side and robot side) | Planned |
| Per-action approval | Planned (designed, not implemented here) |
| Real Unitree hardware | Planned |
| Realtime speech in and out | Planned (prototype uses text) |
| Interrupt evaluation suite | Planned |

## Why Rust

Not for speed. Latency in this loop is dominated by the model and by speech pauses, not by the runtime. Rust is here because:

- The fast loop needs bounded jitter and no garbage-collection pauses, including on edge boards.
- The safety gate and the drivers are where mistakes hurt; ownership and exhaustive matching help there.
- Vendor robot SDKs are C and C++. Rust can call them directly.

## Roadmap

1. Rust core: job model, cancellation, hold, progress stream, approval gate.
2. Isaac Sim backend over Unitree DDS, so the simulator and the robot speak the same protocol.
3. Same skill on a real Unitree robot, switched by configuration.
4. Realtime speech drivers.
5. A reproducible interrupt evaluation: stop, cancel, redirect, resume.
6. Industrial interfaces (OPC UA, PLCs, arm controllers). Not started.

Efferent is research software. It is not safety-certified and is not intended for production lines.

## Prior art

Talking to a robot in real time, and correcting it mid-task, has been done before. We build on and differ from:

- [Gemini Robotics streaming](https://ai.google.dev/gemini-api/docs/robotics-streaming): a live voice model calling robot functions. What happens to the robot on barge-in is left to the application. Efferent is that application layer, made reusable.
- [ELLSA](https://arxiv.org/abs/2510.16756) (and ELLSA-Bench): end-to-end full-duplex listen, see, speak and act, in simulation. A model; Efferent is a runtime and can host such a model.
- [Hi Robot](https://arxiv.org/abs/2502.19417): handles mid-task corrections inside the policy hierarchy.
- [DimOS](https://github.com/dimensionalOS/dimos): agentic operating system for robots in natural language (Python).
- [OM1](https://github.com/OpenMind/OM1): modular AI hardware abstraction layer for robots (Go).
- [dora-rs](https://github.com/dora-rs/dora): Rust dataflow middleware for AI robotics. A possible transport under Efferent rather than a competitor.
- [RAI](https://github.com/RobotecAI/rai): vendor-agnostic agent framework on ROS 2, with voice.

What we add is narrow: skills that run as preemptible jobs and stream progress to a full-duplex model, "interrupt means hold" as a control contract, approval and stop rules carried over from desktop agents, and the same path in simulation and on hardware.

## License

[Apache-2.0](LICENSE)
