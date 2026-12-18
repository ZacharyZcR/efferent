# Realtime speech model

`--provider openai-realtime` or `--provider gemini-live` replaces the chat model and the offline `VAD → ASR → LLM → TTS` pipeline with one bidirectional audio model over a WebSocket: the [OpenAI Realtime API](https://platform.openai.com/docs/guides/realtime) or Google's [Gemini Live API](https://ai.google.dev/api/live) (`BidiGenerateContent`). The model hears the microphone, answers with its own voice, and calls the pack's tools.

> **Status:** both providers are tested only against loopback mock WebSocket servers and the built-in simulator (`--robot sim`, manual clock). Neither has been run against the real OpenAI or Gemini API, with a live microphone, or on hardware. The OpenAI event names follow the GA Realtime API; the Gemini messages follow Google's published `BidiGenerateContent` reference. Expect to adjust both on the first real run.

## Usage

```bash
export OPENAI_API_KEY=...
efferent run --robot sim --provider openai-realtime \
  --mic-cmd "arecord -q -f S16_LE -r 24000 -c 1 -t raw" \
  --speaker-cmd "aplay -q -f S16_LE -r 24000 -c 1 -t raw"

export GEMINI_API_KEY=...
efferent run --robot sim --provider gemini-live \
  --mic-cmd "arecord -q -f S16_LE -r 24000 -c 1 -t raw" \
  --speaker-cmd "aplay -q -f S16_LE -r 24000 -c 1 -t raw"
```

- `--mic-cmd` (required): a shell command writing 24 kHz mono s16le PCM to stdout. It is sent to the model in 100 ms chunks.
- `--speaker-cmd` (optional): a shell command reading 24 kHz mono s16le PCM on stdin. On barge-in it is killed, dropping what it buffered, and restarted with the next audio. Without it the voice is not played; the transcript is still logged.
- `openai-realtime`: `--base-url` (default `wss://api.openai.com/v1/realtime`; `?model=` is appended), `--model` (default `gpt-realtime`), `--key` (default `env:OPENAI_API_KEY`). `--extra` is merged into the session; it cannot set `type`, `model`, `instructions`, `tools`, `tool_choice`, `audio` or `output_modalities`.
- `gemini-live`: `--base-url` (default `wss://generativelanguage.googleapis.com/ws/google.ai.generativelanguage.v1beta.GenerativeService.BidiGenerateContent`, used as is), `--model` (default `gemini-live-1`, sent as `models/<model>` in the setup; it needs non-blocking function calling), `--key` (default `env:GEMINI_API_KEY`). `--extra` is merged into the setup; it cannot set `model`, `generationConfig`, `systemInstruction`, `tools` or `realtimeInputConfig`.
- `--header` works as for the chat providers. `--script` and the offline speech flags (`--ear-cmd`, `--mouth`, …) do not apply. Everything else (`--robot`, `--pack`, approval, hardware mode) is unchanged. Without a realtime `--provider`, `efferent run` behaves exactly as before.

## The loop and the wire

`src/realtime/mod.rs` is one loop for every provider. It owns the socket, the epoch, barge-in, tool batches, the runner and the speaker. A provider is a Sans-IO `Wire` (`src/realtime/openai.rs`, `src/realtime/gemini.rs`) that only translates: `configure` writes the setup, `encode` turns what the loop says (`Up`: audio, ask, cancel, note, tool output, images) into the provider's messages, and `decode` turns the provider's messages into what the loop acts on (`Down`: speech started, person finished, response created with the epoch it was asked in, audio, response done with its tool calls, error). A wire never touches the socket, the runner or the epoch check.

**Safety contract (every `Wire`):** the server never starts a response by itself. A response begins only in answer to the loop's ask, and everything the loop sent before that ask, above all the note that the motion was stopped, is in the model's context before it answers. A provider that cannot be set up this way must not get a `Wire`.

| Loop event | What the runtime does |
| --- | --- |
| The person starts to speak | **Barge-in.** New epoch (nothing asked for before can start), abort the running tool batch (an approval prompt is withdrawn), cancel any open response, hush the speaker, then `Runner::stop` and wait for the hold. The stop is added to the conversation as a `[runtime]` note: "the arms hold" only if the robot confirmed it; otherwise motions stay locked until `confirm` succeeds. |
| The person finished | Ask for a response in the current epoch. |
| A response begins | Remember it if it was asked in the current epoch; one from an older epoch is cancelled at once (where the provider can). |
| Response audio | To the speaker, only if its response is current. Anything else is dropped. |
| A response ends | If it is current and `completed`: its tool calls are one batch for `session::parse_batch` (one bad call, more than one motion, or `hold` with a motion, and nothing runs). Calls of a stale response never run, whatever its status. Calls of an incomplete current response are answered as not run. |

A valid batch runs through `session::run_call`, the same code a chat session uses: motions need `/dev/tty` approval (unless `--no-approval`), `Runner::confirm` must pass, the job starts only in the epoch it was asked in, and `recover` always needs the terminal. Each result goes back to the model. If no motion started, the model is asked again (at most 8 responses before the person or a job speaks again); after a motion starts it waits, as a chat session does. When a job ends, the outcome is added as a `[runtime]` note and the model is asked again. Images from `look` go to the model as image input.

## OpenAI Realtime

On connect the client sends one `session.update`: the pack's system prompt, the full tool table (`pack::tools`, including `hold`, `resume`, `say`, `recover`), PCM audio in and out at 24 kHz, and `server_vad` turn detection with `interrupt_response: true` and `create_response: false`, so the client decides when the model is asked.

| Server event | Loop event |
| --- | --- |
| `input_audio_buffer.speech_started` | The person starts to speak. |
| `input_audio_buffer.committed` | The person finished: `response.create`, tagged with the current epoch in `response.metadata`. |
| `response.created` | A response begins, in the epoch its `metadata` echoes. A stale one gets `response.cancel`. |
| `response.output_audio.delta` (and the beta `response.audio.delta`) | Response audio. |
| `response.done` | A response ends; its `function_call` items are the batch. |
| `error` | Logged. |

Tool calls are taken only from `response.done`, never from `response.function_call_arguments.done`, so a response cut off by barge-in runs nothing. Results go back as `function_call_output` items, notes as user `input_text` messages, images as `input_image` parts.

## Gemini Live

Gemini's automatic activity detection answers by itself as soon as the person stops, before the runtime could add the stop note, and Gemini has no switch like OpenAI's `create_response: false`. So the setup turns it off, and the client does the rest:

- `setup`: `models/<model>`, `responseModalities: ["AUDIO"]`, the prompt as `systemInstruction`, the tools as `functionDeclarations` with `behavior: NON_BLOCKING` (a function without arguments has no `parameters`; Gemini refuses an empty object schema), `realtimeInputConfig.automaticActivityDetection.disabled: true` with `turnCoverage: TURN_INCLUDES_ALL_INPUT`, and `outputAudioTranscription` for the log. Nothing else is sent until `setupComplete`.
- The microphone streams as `realtimeInput.audio` (`audio/pcm;rate=24000`). **No `activityStart` or `activityEnd` is ever sent**: with manual activity detection, the end of an activity starts a turn, and Gemini does not promise to order `realtimeInput` against `clientContent`. The person's audio since the last turn belongs to the next turn.
- **The client hears the person** with a loudness gate in the loop: 200 ms of chunks above about -34 dBFS RMS is the person starting to speak (barge-in), 600 ms below it is the person finished (ask). It has no echo cancellation, so the robot's own voice in the microphone is a barge-in: use headphones or keep the speaker away from the microphone.
- A note (the stop, a job's outcome) is `clientContent` with `turnComplete: false`. An ask is `clientContent` with `turnComplete: true`, the only message that starts a turn. Gemini adds `clientContent` to the context in order, so the stop note is there before the model answers.
- Tool results go back as `toolResponse` with `scheduling: SILENT`, so they do not start a turn either; images as `inlineData` parts of a `clientContent` note.
- Gemini has no cancel. A stale or abandoned turn is dropped by the client, and the next `clientContent` interrupts it on the server.

| Server message | Loop event |
| --- | --- |
| `setupComplete` | The client starts sending. |
| `serverContent.modelTurn` / `outputTranscription` / `toolCall` | A turn begins with its first content. Gemini echoes nothing of the ask, so the wire keeps the epochs of the asks no turn has answered yet and gives each new turn the oldest. A turn nobody asked for is dropped whole. Audio parts are response audio; `toolCall` function calls join the turn's batch. |
| `serverContent.turnComplete` | The turn ends `completed`; its calls are the batch. A bare `turnComplete` with no turn open answers the oldest ask with nothing (the model declined). |
| `serverContent.interrupted` | The turn ends `interrupted`; its calls are answered as not run. A `turnComplete` right after belongs to it. |
| `toolCallCancellation` | Those calls leave the turn, and the turn ends `cancelled`, so none of its calls run. |
| `goAway`, a close frame with a reason | Logged. |

If an ask never gets a turn, later turns are matched to older asks than they answer: they look stale and are dropped. That never lets a stale turn run, but it can drop a current one; the person speaking again asks again.

## Security

- OpenAI: the key goes in `Authorization: Bearer`. Gemini: the key goes in an `x-goog-api-key` header, never in the URL (no `?key=`).
- A key or a credential header (`Authorization`, `X-Api-Key`, `x-goog-api-key`, `*-token`, …) is sent only over `wss://`, or over plain `ws://` to `localhost`, `127.0.0.1` or `[::1]`; a plain `ws://` URL to any other host is refused before connecting.
- The handshake follows no redirects (a `3xx` answer is an error) and uses no environment proxy.
- Errors carry no URL, header or body; the key and headers are never logged.
- Unlike offline speech, **raw microphone audio is sent to the model API**, continuously, for as long as the session runs, with either provider.

## Tests

`cargo test realtime` runs everything on loopback, with no network and no key:

- `realtime::tests::barge_in_during_a_pick_holds_drops_stale_audio_and_replans` (OpenAI): a mock server and `SimRobot` (manual clock, supermarket scene). The model picks the apple; while the arm moves, the person speaks: the arm holds (confirmed, no drift for 1 s). The model starts to answer, the person speaks again, and the server still sends audio and a completed `pick` of the old answer: none of it is played or run. The model's new plan picks the tangerine to the end. Checked: no audio of an interrupted answer after its hush, no goal of the cancelled pick sent again, one confirmed hold, only the two current plans planned.
- `realtime::gemini_tests::barge_in_during_a_pick_holds_drops_stale_audio_and_replans` (Gemini): the same story against a Gemini mock that sends binary frames, with the person's voice as loud and silent microphone chunks. Also checked: the key arrives in `x-goog-api-key` and not in the URL, the setup disables automatic activity detection and declares non-blocking tools, nothing is sent before `setupComplete`, the stop note (`turnComplete: false`) arrives before the next ask, no activity signal is ever sent, and tool results go back `SILENT` with their function names.
- `an_unconfirmed_stop_on_barge_in_locks_out_every_later_motion` (OpenAI): the simulator refuses the cancel; the model is told the robot did not confirm the stop, motions lock, and the model's next `pick` is rejected without any motion command.
- `GeminiWire` on its own: turns matched to asks oldest first (unasked, interrupted and declined turns), withdrawn calls, binary and close frames, and the loudness gate.
- `keys_go_only_over_wss_or_to_loopback`, `keys_go_only_in_a_header_over_wss_or_to_loopback`, `a_redirect_is_not_followed`: the transport guards above.

## Limits

- No `conversation.item.truncate` (OpenAI) or equivalent: after a barge-in the model's transcript still holds what it generated but the person never heard.
- No input transcription, so the log records that the person spoke, not what they said.
- Audio is fixed at 24 kHz mono PCM16; the voice is the server default.
- Gemini Live: the loudness gate has fixed thresholds and no echo cancellation; it is a stand-in for the offline ear's Silero VAD with AEC, which the realtime path does not use yet. Whether Gemini handles audio without activity signals, `SILENT` tool results and non-blocking calls as its reference says is unverified until the first real run.
