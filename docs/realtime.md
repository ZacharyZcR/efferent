# Realtime speech model

`--provider openai-realtime` replaces the chat model and the offline `VAD → ASR → LLM → TTS` pipeline with one bidirectional audio model: the [OpenAI Realtime API](https://platform.openai.com/docs/guides/realtime) over a WebSocket (`src/realtime.rs`). The model hears the microphone, answers with its own voice, and calls the pack's tools. Barge-in comes from the server's voice activity detection.

> **Status:** tested only against a loopback mock WebSocket server and the built-in simulator (`--robot sim`, manual clock). It has not been run against the real OpenAI Realtime API, with a live microphone, or on hardware. The event names follow the GA Realtime API; expect to adjust them on the first real run.

## Usage

```bash
export OPENAI_API_KEY=...
efferent run --robot sim --provider openai-realtime \
  --mic-cmd "arecord -q -f S16_LE -r 24000 -c 1 -t raw" \
  --speaker-cmd "aplay -q -f S16_LE -r 24000 -c 1 -t raw"
```

- `--mic-cmd` (required): a shell command writing 24 kHz mono s16le PCM to stdout. It is sent to the model in 100 ms chunks.
- `--speaker-cmd` (optional): a shell command reading 24 kHz mono s16le PCM on stdin. On barge-in it is killed, dropping what it buffered, and restarted with the next audio. Without it the voice is not played; the transcript is still logged.
- `--base-url` (default `wss://api.openai.com/v1/realtime`; `?model=` is appended), `--model` (default `gpt-realtime`), `--key` (default `env:OPENAI_API_KEY`), `--header` and `--extra` (merged into the session; it cannot set `type`, `model`, `instructions`, `tools`, `tool_choice`, `audio` or `output_modalities`) work as for the chat providers.
- `--script` and the offline speech flags (`--ear-cmd`, `--mouth`, …) do not apply. Everything else (`--robot`, `--pack`, approval, hardware mode) is unchanged. Without `--provider openai-realtime`, `efferent run` behaves exactly as before.

## Protocol

On connect the client sends one `session.update`: the pack's system prompt, the full tool table (`pack::tools`, including `hold`, `resume`, `say`, `recover`), PCM audio in and out at 24 kHz, and `server_vad` turn detection with `interrupt_response: true` and `create_response: false`, so the client decides when the model is asked.

| Server event | What the runtime does |
| --- | --- |
| `input_audio_buffer.speech_started` | **Barge-in.** New epoch (nothing asked for before can start), abort the running tool batch (an approval prompt is withdrawn), cancel any open response (`response.cancel`), hush the speaker, then `Runner::stop` and wait for the hold. The stop is added to the conversation as a `[runtime]` note: "the arms hold" only if the robot confirmed it; otherwise motions stay locked until `confirm` succeeds. |
| `input_audio_buffer.committed` | The person finished: `response.create`, tagged with the current epoch in `response.metadata`. |
| `response.created` | Remember the response if it was asked in the current epoch; one from an older epoch is cancelled at once. |
| `response.output_audio.delta` (and the beta `response.audio.delta`) | To the speaker, only if its response is current. Anything else is dropped. |
| `response.done` | If the response is current and `completed`: its `function_call` items are one batch for `session::parse_batch` (one bad call, more than one motion, or `hold` with a motion, and nothing runs). Calls of a stale response never run, whatever its status. Calls of an incomplete current response are answered as not run. |
| `error` | Logged. |

Tool calls are taken only from `response.done`, never from `response.function_call_arguments.done`, so a response cut off by barge-in runs nothing. A valid batch runs through `session::run_call`, the same code a chat session uses: motions need `/dev/tty` approval (unless `--no-approval`), `Runner::confirm` must pass, the job starts only in the epoch it was asked in, and `recover` always needs the terminal. Each result goes back as a `function_call_output` item. If no motion started, the model is asked again (at most 8 responses before the person or a job speaks again); after a motion starts it waits, as a chat session does. When a job ends, the outcome is added as a `[runtime]` note and the model is asked again. Images from `look` are sent as `input_image` parts.

## Security

- The key goes in `Authorization: Bearer`. A key or a credential header (`Authorization`, `X-Api-Key`, `*-token`, …) is sent only over `wss://`, or over plain `ws://` to `localhost`, `127.0.0.1` or `[::1]`; a plain `ws://` URL to any other host is refused before connecting.
- The handshake follows no redirects (a `3xx` answer is an error) and uses no environment proxy.
- Errors carry no URL, header or body; the key and headers are never logged.
- Unlike offline speech, **raw microphone audio is sent to the model API**, continuously, for as long as the session runs.

## Tests

`cargo test realtime` runs everything on loopback, with no network and no key:

- `barge_in_during_a_pick_holds_drops_stale_audio_and_replans`: a mock server and `SimRobot` (manual clock, supermarket scene). The model picks the apple; while the arm moves, the person speaks: the arm holds (confirmed, no drift for 1 s). The model starts to answer, the person speaks again, and the server still sends audio and a completed `pick` of the old answer: none of it is played or run. The model's new plan picks the tangerine to the end. Checked: no audio of an interrupted answer after its hush, no goal of the cancelled pick sent again, one confirmed hold, only the two current plans planned.
- `an_unconfirmed_stop_on_barge_in_locks_out_every_later_motion`: the simulator refuses the cancel; the model is told the robot did not confirm the stop, motions lock, and the model's next `pick` is rejected without any motion command.
- `keys_go_only_over_wss_or_to_loopback`, `a_redirect_is_not_followed`: the transport guards above.

## Limits

- No `conversation.item.truncate`: after a barge-in the model's transcript still holds what it generated but the person never heard.
- No input transcription, so the log records that the person spoke, not what they said.
- Audio is fixed at 24 kHz mono PCM16; the voice is the server default.
