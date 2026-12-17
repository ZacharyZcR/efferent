# Efferent

**An open runtime between AI models and robots: one interface for simulation and real hardware, and every motion can be interrupted.**

[中文](README.zh-CN.md)

> **Status: early.** The Rust runtime (v0.1) runs end to end in simulation, through one simulator backend, with two models (DeepSeek V4.1 Flash and a self-hosted Qwen4-35B-A3B). It has not been run on a real robot. See [Status](#status).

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
- **Full duplex.** A person can interrupt while the robot moves, by voice (optional offline Chinese speech in and out) or typed text. The robot does not wait for its turn to finish before it listens.
- **Interrupt means hold.** When a person interrupts, the current motion is cancelled and the robot holds its pose. It does not just stop sending commands, and it never resends a target that was cancelled.
- **Safety is part of the interface.** Preemptible skills, per-action approval and a stop that always wins are first-class concepts, not add-ons.

## What we have measured

Two runs in simulation, one with the Python prototype and one with the Rust runtime v0.1. They are evidence that the loop works, not a benchmark.

| | |
|---|---|
| Setup | `unitree_sim_isaaclab` task `Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint` (Unitree G1-D with Dex1 grippers), Isaac Sim 6.2 + Isaac Lab 3.0, about 0.33× real time. The runtime reached the simulator over an SSH tunnel. |
| Model | DeepSeek V4.1 Flash; a text-only turn took 0.4–0.8 s, a turn with a camera image about 2.2 s |
| Script | "Bring me an apple." Then, 1.5 s into the left arm's reach to the apple: "No, the tangerine, not the apple." ([examples/demo.json](examples/demo.json)) |
| Input | The interrupt was delivered as text. Speech recognition and end-of-speech detection are not included in these times. |
| Interrupt → hold confirmed | Prototype 130 ms, Rust 129 ms: from the text reaching the runtime to the simulator confirming the arm goal was cancelled and the arms switched to hold. Not the time until the arm is physically still. |
| Interrupt → new plan executing | Prototype 0.88 s, Rust 0.64 s: from the text reaching the runtime to the new pick job starting. Includes one model turn (0.74 s and 0.37 s). |
| Result | Both runs: the right arm picked the tangerine. Grasp confirmed by the gripper reading (Rust run: holding, 68.8 mm open) and by ground-truth object height (Rust run: lifted 0.118 m); the apple was not touched. |

A recording will be added. Times are wall clock; arm motion itself runs at simulation speed.

### Speaking instead of typing (v0.2)

Two more runs of the same demo on a second simulator instance, with both lines spoken through the offline ear ([examples/demo-voice.json](examples/demo-voice.json)) and the robot's lines synthesised by the mouth. The speech was synthetic (MeloTTS) and played from wav files into the ear at real-time pace: no person and no microphone. Three simulator instances shared the host (about 0.26× real time). Speech ran on the CPU of the machine running the runtime (Intel Core Ultra 9 285K, WSL2). Start and end of speech are the voice detector's estimates; "hold confirmed" means the same as above.

| | Hold when the words arrive (default) | Hold on voice onset (`--hold-on-onset`) |
|---|---|---|
| End of speech → text reaches the runtime | 495 ms | 498 ms |
| Start of speech → hold confirmed | 2.92 s (the line lasted 2.4 s) | 261 ms |
| End of speech → hold confirmed | 534 ms | already holding |
| End of speech → new pick job started | 1.29 s (model turn 0.71 s) | 1.73 s (model turn 1.19 s) |
| Result | Right arm holding the tangerine (gripper: holding, 69 mm) | Right arm holding the tangerine (gripper: holding, 68.8 mm) |

The apple's position was not checked in these two runs. The ear alone, on the three recordings, three times each: 442–498 ms from the end of speech to the text, of which recognition took 32–71 ms and the rest is the 0.4 s of silence that ends an utterance; a voice onset was reported 230–254 ms after the start of speech.

## How it works

Three loops, each with one job:

1. **Slow loop: the model.** Sees camera frames and speech, calls skills, talks back. A model turn can be abandoned at any time.
2. **Middle loop: skills.** A skill is a validated plan that runs as a background job. It reports progress while it runs and can be preempted.
3. **Fast loop: the robot driver.** Turns goals into commands and owns "hold".

When the person speaks during motion, the order is fixed:

1. Abandon the current model turn, so it cannot issue a stale action.
2. Cancel the running goal. The robot holds.
3. Give the model what was said and what the robot was doing, and let it plan again.

Rules the Rust runtime enforces (each covered by a unit test against a fake robot):

- Validate a whole plan before the first command is sent. One invalid tool call, or more than one motion in a model reply, and nothing in that reply runs.
- After every wait, check for cancellation before sending the next command. A stop cancels the job's own goal by id; a goal still in flight is cancelled as soon as its id comes back. A cancelled target is never sent again.
- A new job starts only after the cancelled one has fully exited, so a late command from the old job cannot preempt the new one.
- Nothing an abandoned model turn asked for can start.
- A stop the robot does not confirm (the cancel fails or times out) is reported as unconfirmed, not as a hold, and blocks every new motion until the runtime sees the goal ended or cancels it again. The same holds when a step fails and the goal it left behind cannot be cancelled.
- When a command fails and the robot or simulator no longer answers, the job is aborted: nothing more is sent, not even a cancel, and motions stay blocked until it answers again. The model is told, so it can tell the person.
- Approval comes from a channel the model cannot write to: the controlling terminal (`/dev/tty`), with a new four-digit code for every motion. Stdin and scripts can never approve; without a terminal every motion is refused. Approval is off only with an explicit `--no-approval`.

## Run it

Needs Rust (stable) and the `unitree_sim_isaaclab` launcher running the supermarket task with the robot at the produce counter. The runtime only talks to a launcher on this machine; forward a remote one:

```sh
ssh -N -L 18090:127.0.0.1:8090 <simulator host>
cargo build --release
./target/release/efferent run --launcher http://127.0.0.1:18090                      # type one line per utterance
./target/release/efferent run --launcher http://127.0.0.1:18090 --script examples/demo.json --no-approval
```

The model is a driver too. By default it is DeepSeek V4.1 Flash, with the key read once at start from `~/.pi/agent/auth.json` (`deepseek.key`). Any OpenAI-compatible chat API with tool calling works the same way:

```sh
./target/release/efferent run --launcher http://127.0.0.1:18090 \
  --provider openai --base-url http://127.0.0.1:8000/v1 --model qwen4-35b-a3b
```

`--key` says where the key comes from: `auth:<entry>` (an entry in `~/.pi/agent/auth.json`), `env:<VAR>`, or `none` (the default for `openai`). `--header 'Name: value'` adds a request header (repeatable), `--extra '<JSON object>'` adds fields to every request body (for example `'{"chat_template_kwargs":{"enable_thinking":false}}'` on vLLM). Keys and headers are never logged.

Events go to `runs/<UTC time>.jsonl`: `person`, `hold` (with `ms` from the utterance), `start` (`since_utterance_ms`), `progress`, `job`, `stale`, `model`, `tool`, `say`.

### Speak to it

Optional, offline, CPU only; details in [docs/speech.md](docs/speech.md). Fetch the models once (about 420 MB, checked by sha256) and build with the `speech` feature:

```sh
scripts/fetch-speech-models.sh                  # into ~/.cache/efferent/models
cargo build --release --features speech         # downloads sherpa-onnx's prebuilt library; needs an HTTP proxy, not SOCKS

# Check the microphone and the timings, without a robot or a model
./target/release/efferent listen --ear-cmd "parecord --raw --format=s16le --rate=16000 --channels=1"     # Linux
./target/release/efferent listen --ear-cmd "ffmpeg -loglevel quiet -f avfoundation -i :0 -ac 1 -ar 16000 -f s16le -"  # macOS

# Talk to the robot and hear it answer
./target/release/efferent run --launcher http://127.0.0.1:18090 \
    --ear-cmd "parecord --raw --format=s16le --rate=16000 --channels=1" --mouth-cmd paplay           # Linux
./target/release/efferent run --launcher http://127.0.0.1:18090 \
    --ear-cmd "ffmpeg -loglevel quiet -f avfoundation -i :0 -ac 1 -ar 16000 -f s16le -" --mouth-cmd afplay  # macOS

# Replay the demo from recordings: the wav files go through the same ear
./target/release/efferent run --launcher http://127.0.0.1:18090 --script examples/demo-voice.json --no-approval --mouth
```

Any utterance holds the robot before its words are looked at, so a misheard "stop" still stops it. `--hold-on-onset` holds as soon as a voice starts, before the words are recognised. `--barge-in filter|off|on` decides what happens to speech heard while the robot itself is talking (default: drop what reads like its own echo). Windows is not supported for audio yet.

In interactive mode the person and the approval prompt share one terminal; when a motion asks for approval, answer the prompt before saying something new. A line read as speech can never approve, it withdraws the request.

## Status

| Part | State |
|---|---|
| Full-duplex loop (abandon → hold → replan) | Rust v0.1, simulation only, one run |
| Preemptible skills with progress (pick, reach, home, grip) | Rust v0.1, simulation only; only pick was exercised in the simulator run |
| Isaac Sim backend (`unitree_sim_isaaclab`) | Rust v0.1, through its HTTP launcher (loopback only, allowlisted tools) |
| Rust runtime core (jobs, cancel, hold, progress) | v0.1, a single crate |
| Driver interface, robot side | A Rust trait with two drivers: the Isaac launcher, and Unitree DDS (next row) |
| DDS backend (`--robot dds`, optional feature `dds`) | Motion over Unitree DDS. Camera frames over teleimager's ZMQ streams, the protocol the real robot uses (`--camera teleimager:<host>`; one simulator run), or from the launcher; object positions still from the simulator's ground truth. Simulator only, refuses anything else. The demo script ran in simulation, two runs after the last fix: the same pick skill picked the tangerine. DDS backend: no collision avoidance. Built and tested weekly and on demand in CI (CycloneDDS 0.10.5 from source). See [docs/dds.md](docs/dds.md) |
| Driver interface, AI side | A Rust trait (`Model`) with one driver for OpenAI-compatible chat APIs, configured from the command line. The demo script ran in simulation through it with DeepSeek V4.1 Flash and with a self-hosted Qwen4-35B-A3B (vLLM), one run each. Session flow is unit-tested against a scripted model. No realtime speech driver yet |
| Per-action approval | Implemented (terminal code); unit-tested, not used in the simulator run (`--no-approval`) |
| Driving the base | Python prototype only; its stop needs its own design |
| Real Unitree hardware | Planned |
| Realtime speech in and out | Optional feature `speech`: offline Chinese ear (Silero VAD + Paraformer) and mouth (MeloTTS) on CPU. Run on Linux only, with synthesised speech from wav files (unit tests and two simulator runs); not yet with a person at a microphone, and not yet on macOS (the macOS commands above are untested). No acoustic echo cancellation (the robot's own voice is filtered by text). |
| Interrupt evaluation suite | Planned |

## Why Rust

Not for speed. Latency in this loop is dominated by the model and by speech pauses, not by the runtime. Rust is here because:

- The fast loop needs bounded jitter and no garbage-collection pauses, including on edge boards.
- The safety gate and the drivers are where mistakes hurt; ownership and exhaustive matching help there.
- Vendor robot SDKs are C and C++. Rust can call them directly.

## Roadmap

1. Rust core: job model, cancellation, hold, progress stream, approval gate. (v0.1 done for the Isaac backend.)
2. Isaac Sim backend over Unitree DDS, so the simulator and the robot speak the same protocol. (v0.2: arm motion in the simulator; camera frames over teleimager ZMQ or from the launcher; object positions still from the launcher.)
3. Same skill on a real Unitree robot, switched by configuration.
4. Realtime speech drivers. (v0.2: offline Chinese ear and mouth; echo cancellation and more languages are open.)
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
