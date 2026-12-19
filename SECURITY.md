# Security Policy

> Efferent is research software. It is not safety-certified and is not intended for production lines or unattended operation around people.

## Reporting a vulnerability

**Do not report security vulnerabilities in public GitHub issues.**

Please use GitHub's private vulnerability reporting for this repository:

- <https://github.com/ZacharyZcR/efferent/security/advisories/new>

Include a clear description of the issue, the affected files or Cargo features, and steps to reproduce (a failing unit test is ideal).

## Runtime data flow and trust boundaries

The descriptions below match the current implementation in `src/`.

### Model API (`src/model.rs`, `src/session.rs`)

When running a session, Efferent sends HTTP `POST` requests to `<base_url>/chat/completions` (default: `https://api.deepseek.com/chat/completions`, or whatever `--base-url` is configured with `--provider openai`), or with `--provider anthropic` to `<base_url>/v1/messages` (default: `https://api.anthropic.com/v1/messages`) with the key in `x-api-key`.

Each request may include:

- The system prompt (`src/system.md`) and tool definitions.
- Conversation messages: typed text, script lines, or locally transcribed speech text; prior model replies (including configured kept fields such as `reasoning_content` for DeepSeek, and the reply's content blocks, thinking blocks included, for Anthropic); and runtime job/interrupt status notes.
- Scene and robot data returned by tools: object names and base-frame positions from `find` (`scene_get_objects`), and end-effector/lift/waist state from `state` (`get_ee_pose` or DDS state).
- Camera images: base64-encoded JPEG frames (`head`, `left_wrist`, or `right_wrist`) attached whenever the model calls `look`.

Transport safeguards:

- HTTP redirects are disabled (`reqwest::redirect::Policy::none()`).
- Requests carrying an API key are refused over plain `http://` unless the host is loopback (`localhost`, `127.0.0.1`, or `[::1]`). Remote endpoints with a key require `https://`.
- Requests to loopback model endpoints bypass environment proxies (`no_proxy()`).
- Model replies that are truncated (`finish_reason` other than `stop` or `tool_calls`; for Anthropic, `stop_reason` other than `end_turn`, `tool_use` or `stop_sequence`), contain an error object, or carry a malformed `tool_use` block are rejected as a whole so none of their tool calls run.

### Realtime speech models (`src/realtime/`, `--provider openai-realtime` or `gemini-live`)

With `--provider openai-realtime`, Efferent opens a WebSocket to `<base_url>?model=<model>` (default `wss://api.openai.com/v1/realtime`) with the key in `Authorization: Bearer`. With `--provider gemini-live`, it opens a WebSocket to `<base_url>` (default Google's `BidiGenerateContent` endpoint on `generativelanguage.googleapis.com`) with the key in an `x-goog-api-key` header, never in the URL; the model goes in the first message. Unlike offline speech, **raw microphone audio from `--mic-cmd` is streamed to the model API** for the whole session, along with the system prompt, tool definitions, tool results, runtime notes and `look` images.

- A key or credential header is refused over plain `ws://` unless the host is loopback (`localhost`, `127.0.0.1`, or `[::1]`).
- The WebSocket handshake follows no redirects and uses no environment proxy. Errors and logs carry no URL, header or key.
- Neither server may start a response by itself: OpenAI's voice detection is set to `create_response: false`, and Gemini's automatic activity detection is disabled, so a model answers only when the runtime asks, after the note that a motion was stopped.
- With `gemini-live`, barge-in comes from a loudness gate on the client with fixed thresholds, after an echo canceller tested only on synthetic audio: echo it misses (a path longer than 128 ms, a drifting delay) counts as the person and stops the motion, and a person quieter than the gate is not heard at all.
- `--mic-cmd` and `--speaker-cmd` run user-supplied shell commands via `sh -c "exec ..."`. Pass only trusted local commands.
- Both providers are tested only against loopback mock servers and `--robot sim`; neither has been run against the real OpenAI or Gemini API or a live microphone ([docs/realtime.md](docs/realtime.md)).

### Simulator launcher (`src/robot.rs`, `src/eval/reset.rs`)

The launcher HTTP client only connects to loopback (`http://127.0.0.1`, `http://localhost`, or `http://[::1]`), with proxies and HTTP redirects disabled (`no_proxy()`, `Policy::none()`). To reach a simulator on another host, forward it explicitly with `ssh -L`.

Tool allowlists are checked before any request leaves the process:

- `IsaacLauncher::new` (`--robot launcher`): `move_ee`, `get_goal`, `cancel_goal`, `set_gripper`, `scene_get_objects`, `get_ee_pose`, `sim_status`, `GET /api/camera`, and `GET /api/state?dds=1`. It cannot call `reset_sim`, `launch_sim`, `stop_sim`, `drive_base`, or `release_arms`.
- `IsaacLauncher::perception` (`--robot dds`): `scene_get_objects`, `release_arms`, `sim_status`, and `GET /api/camera`. It cannot command arms or grippers through the launcher.
- `SceneReset` (used only by `efferent-eval`, never handed to `Session` or `Runner`): `reset_sim` (`kind=object`).

### Unitree DDS (`src/dds/`, feature `dds`)

`check_simulator` restricts `--robot dds` to DDS domain `1` on interface `lo` (loopback). Any other domain or network interface is refused unless hardware mode is on. Before taking over, the driver listens on `rt/lowcmd` for another writer and refuses to start (or stops commanding) if one is present.

### Hardware mode (`--hardware-ack`; never run on a real robot)

- It is off by default; without it the DDS lock above applies. With it, `--no-approval` is refused, and `efferent-eval` (which runs without approval) refuses it.
- On `--robot dds` it lifts the domain and interface lock and runs the driver under limits on joint speed and acceleration, TCP speed, acceleration and rotation rate, and a workspace box for `move_ee` targets (`HardwareGuardrails` in `src/dds/driver.rs`). A `--hardware-limits` file can only lower them: any value above the built-in ceiling, or invalid, refuses the start.
- On every backend it runs the pre-flight gate (`run_preflight` in `src/conformance.rs`, list in [docs/architecture.md](docs/architecture.md#pre-flight-gate)) before the first model turn, after the probe motion is approved on the terminal. Any failed check ends the run. On `--robot ext` the gate also requires `deadman_ms` of at most 1000 and an answered heartbeat; it does not trip the deadman (`efferent conformance` does).
- These checks are tested in simulation only. They do not replace a hardware e-stop or a certified safety controller.

### Offline speech (`src/speech/`, feature `speech`)

Voice activity detection (Silero VAD), speech recognition (Paraformer), and speech synthesis (MeloTTS) run offline on the local CPU. Raw audio is not sent to the model API; only recognised text enters the conversation.

- `--ear-cmd` and `--mouth-cmd` run user-supplied shell commands via `sh -c "exec ..."`. Pass only trusted local commands.
- At build/setup time, `sherpa-onnx` downloads a prebuilt static library from GitHub releases (unless `SHERPA_ONNX_LIB_DIR` is set), and `scripts/fetch-speech-models.sh` downloads model weights from `k2-fsa/sherpa-onnx` releases with pinned SHA-256 verification.

### Credentials and local logs (`src/model.rs`, `src/lib.rs`, `src/log.rs`)

- API keys are read once at startup from `~/.pi/agent/auth.json` (`--key auth:<entry>`) or an environment variable (`--key env:<VAR>`) and stay in process memory only (`Key`).
- `Key`'s `Debug` implementation prints `Key(<redacted>)`; missing-key errors do not echo file contents; `Error::network` strips URLs, headers, and bodies; keys and `--header` values are never logged.
- Session logs under `runs/` (`<UTC>.jsonl`, `<UTC>-dds.jsonl`, `<UTC>-say/say-N.wav`, and `efferent-eval` results) record conversation text, tool calls, truncated tool outputs, and motion traces. They do not contain credentials, but should still be treated as local session data.

### Motion approval (`src/approval.rs`)

By default, every motion plan and fault recovery (`recover`) requires a person to enter a fresh four-digit code on the controlling terminal (`/dev/tty`). In terminal mode, stdin, pipes, files, scripts and model output cannot approve a request. Without a terminal, requests are refused. The `run` flag `--no-approval` and simulation evaluation can waive motion approval. Neither authorizes fault recovery.

**Simulators only.** With [`efferent serve --approval host`](docs/serve-protocol.md#approval-and-loss), the trusted host approves both motions and `recover` over the control channel. This delegates the terminal operator's authority to the host. Each recovery requires a separate approval bound to the current fault. Missing replies, disconnects and timeouts deny approval. Hardware mode requires `--approval tty` and rejects `--approval host` at startup.
