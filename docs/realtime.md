# Realtime speech model

`--provider openai-realtime` or `--provider gemini-live` replaces the chat model and the offline `VAD → ASR → LLM → TTS` pipeline with one bidirectional audio model over a WebSocket: the [OpenAI Realtime API](https://platform.openai.com/docs/guides/realtime) or Google's [Gemini Live API](https://ai.google.dev/api/live) (`BidiGenerateContent`). The model hears the microphone, answers with its own voice, and calls the pack's tools.

> **Status:** both providers are tested only against loopback mock WebSocket servers and the built-in simulator (`--robot sim`, manual clock). Neither has been run against the real OpenAI or Gemini API, with a live microphone, or on hardware. The echo canceller and `--listen steer` are tested only on synthetic audio and transcripts against those mocks. The OpenAI event names follow the GA Realtime API; the Gemini messages follow Google's published `BidiGenerateContent` reference. Expect to adjust both on the first real run.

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
- `--listen stop` (default) or `--listen steer` with `--steer-due-ms`, as for a chat model; see [Steer](#steer-simulator-only). Hardware mode (`--hardware-ack`) rejects `--listen steer` before connecting, and so does an external driver that does not declare `capabilities.simulated=true`.
- `--header` works as for the chat providers. `--script` and the offline speech flags (`--ear-cmd`, `--mouth`, …) do not apply. Everything else (`--robot`, `--pack`, approval, hardware mode) is unchanged. Without a realtime `--provider`, `efferent run` behaves exactly as before.

## The loop and the wire

`src/realtime/mod.rs` is one loop for every provider. It owns the socket, the epoch, barge-in, tool batches, the runner and the speaker. A provider is a Sans-IO `Wire` (`src/realtime/openai.rs`, `src/realtime/gemini.rs`) that only translates: `configure` writes the setup, `encode` turns what the loop says (`Up`: audio, ask, cancel, note, tool output, images) into the provider's messages, and `decode` turns the provider's messages into what the loop acts on (`Down`: speech started, person finished, the person's words so far, response created with the epoch it was asked in, audio, response done with its tool calls, error). A wire never touches the socket, the runner or the epoch check.

**Safety contract (every `Wire`):** the server never starts a response by itself. A response begins only in answer to the loop's ask, and everything the loop sent before that ask, above all the note that the motion was stopped, is in the model's context before it answers. A provider that cannot be set up this way must not get a `Wire`.

| Loop event | What the runtime does |
| --- | --- |
| The person starts to speak | **Barge-in** (`--listen steer` with a job running: see [Steer](#steer-simulator-only)). New epoch (nothing asked for before can start), abort the running tool batch (an approval prompt is withdrawn), cancel any open response, hush the speaker, then `Runner::stop` and wait for the hold. The stop is added to the conversation as a `[runtime]` note: "the arms hold" only if the robot confirmed it; otherwise motions stay locked until `confirm` succeeds. |
| The person finished | Ask for a response in the current epoch. |
| A response begins | Remember it if it was asked in the current epoch; one from an older epoch is cancelled at once (where the provider can). |
| Response audio | To the speaker, only if its response is current. Anything else is dropped. |
| A response ends | If it is current and `completed`: its tool calls are one batch for `session::parse_batch` (one bad call, more than one motion, or `hold` with a motion, and nothing runs). Calls of a stale response never run, whatever its status. Calls of an incomplete current response are answered as not run. |

| The person's words so far | Logged once complete. With `--listen steer`, a stop word stops a running job at once. |

A valid batch runs through `session::run_call`, the same code a chat session uses: motions need `/dev/tty` approval (unless `--no-approval`), `Runner::confirm` must pass, the job starts only in the epoch it was asked in, and `recover` always needs the terminal. Each result goes back to the model. If no motion started, the model is asked again (at most 8 responses before the person or a job speaks again); after a motion starts it waits, as a chat session does. When a job ends, the outcome is added as a `[runtime]` note and the model is asked again. Images from `look` go to the model as image input.

## Room Tidy raw visual feedback

With `--pack room_tidy --control raw --perception vision`, successful
`move_ee`, `delta_ee` and `grip` jobs automatically read the moving arm's
wrist camera using `Pack::follow_up`, just like a chat session. Completion,
camera calibration (or a capture error), and any JPEG are sent to the
provider before requesting the next response. There is no extra model turn
just to call `look` after every arm action.

Camera I/O runs separately from the voice loop: microphone forwarding,
barge-in and socket events keep being processed while it waits. A newer
epoch/job, a fault or shutdown cancels the pending read; a stale image must
not be attached to the person's next utterance or cause another response.
`skill` and `oracle` modes, non-arm motions and unsuccessful jobs keep their
existing behavior. This does not change the robot's controller or add
continuous video streaming. See [Room Tidy](room-tidy-bench.md#perception-and-tools).

The provider tests cover wire-format JPEG/calibration delivery and synthetic
voice interruption during a delayed read. These are loopback tests, not
claims about live API compatibility, network latency or hardware performance.

## Echo cancellation

Before the microphone goes to the server or the loudness gate, the loop takes the robot's own voice out of it with the sparse block NLMS echo canceller the offline ear uses (`src/aec.rs`, pure Rust, no `sherpa-onnx`), run at 24 kHz in 20 ms blocks. Its reference is the response audio the loop sends to `--speaker-cmd`, aligned to the microphone by sample count from the first chunk after the audio arrives; the canceller learns the remaining delay (player start, device buffers, room) per tap, up to 128 ms, and freezes while the person talks over the robot (double talk), so their voice passes through. A hush drops the voice not yet played and resets the canceller, as a new player can have another delay. While nothing has played for 128 ms the microphone passes through untouched.

It matters most for Gemini Live, where the loop's loudness gate decides barge-in: without it the robot's voice in the microphone is a barge-in. With OpenAI it cleans the audio before the server's voice detection.

This is tested only on synthetic audio: a voiced and noisy robot voice reflected over four paths, with and without a person's voice on top. It has not met a real speaker, microphone or room. An echo path longer than 128 ms, a delay that drifts, a speaker that clips, or a player that buffers far more than its first chunk will leave echo behind, and the gate can then still take the robot's voice for the person.

## Steer (simulator only)

`--listen steer` works as for a chat model ([listening during motion](architecture.md#listening-during-motion)), with the realtime loop's events:

- The person starts to speak while a job runs: the loop hushes the speaker and drops what was asked for before (a new epoch), but does not stop the job. Without a running job it is a normal barge-in.
- The person's words, from the input transcription, contain a stop word (`session::stop_word`, the one lexicon of the whole crate), even in a partial transcript mid-sentence, while a job runs: the job is stopped at once, as in a barge-in, and the stop is added as a note. Once per utterance. A stop word only ever stops; it never resumes a job, and a stopped job still needs the person to speak again before `resume`. With no job running a stop word does nothing, so a late "go to the bus stop" does not cancel the model's answer. If the transcript comes only after the person finished and the stop cancelled a job or an answer, the model is asked again with the stop in its context.
- The person finished while the job still runs: any answer still open (say, to a job note that came while they spoke) is dropped, so only an answer to what they said can clear the deadline; then a note tells the model the job was not stopped, the model is asked, and the steer deadline starts (`--steer-due-ms` after this; a later utterance keeps the first deadline).
- The deadline passes while the job still runs and the model has not answered: the job is stopped (`steer timeout`), a note says so and the model is asked again. A model `hold` stops it as usual.
- The deadline is cleared when a current response completes with no tool calls, a job ends or faults, or any stop happens.

In steer mode the system prompt gets the same exception sentence as a chat session, and the setup asks the provider to transcribe the person's audio. **Input transcription is on only in steer mode**: with `--listen stop` the setup carries no transcription field, nothing extra is billed, and the person's words are not logged. The transcription that carries the stop words is the provider's own, asynchronous to the audio: a stop word reaches the loop only when the provider has transcribed it, which is later than a loudness onset. A transcript late enough can stop a motion the same utterance asked for; a stop is the safe side.

## OpenAI Realtime

On connect the client sends one `session.update`: the pack's system prompt, the full tool table (`pack::tools`, including `hold`, `resume`, `say`, `recover`), PCM audio in and out at 24 kHz, input transcription with `gpt-4o-mini-transcribe` (steer mode only), and `server_vad` turn detection with `interrupt_response: true` and `create_response: false`, so the client decides when the model is asked.

| Server event | Loop event |
| --- | --- |
| `input_audio_buffer.speech_started` | The person starts to speak. |
| `input_audio_buffer.committed` | The person finished: `response.create`, tagged with the current epoch in `response.metadata`. |
| `conversation.item.input_audio_transcription.delta` / `.completed` | Steer mode only: the person's words so far, the deltas of one item added up, then the complete transcript. |
| `response.created` | A response begins, in the epoch its `metadata` echoes. A stale one gets `response.cancel`. |
| `response.output_audio.delta` (and the beta `response.audio.delta`) | Response audio. |
| `response.done` | A response ends; its `function_call` items are the batch. |
| `error` | Logged. |

Tool calls are taken only from `response.done`, never from `response.function_call_arguments.done`, so a response cut off by barge-in runs nothing. Results go back as `function_call_output` items, notes as user `input_text` messages, images as `input_image` parts.

## Gemini Live

Gemini's automatic activity detection answers by itself as soon as the person stops, before the runtime could add the stop note, and Gemini has no switch like OpenAI's `create_response: false`. So the setup turns it off, and the client does the rest:

- `setup`: `models/<model>`, `responseModalities: ["AUDIO"]`, the prompt as `systemInstruction`, the tools as `functionDeclarations` with `behavior: NON_BLOCKING` (a function without arguments has no `parameters`; Gemini refuses an empty object schema), `realtimeInputConfig.automaticActivityDetection.disabled: true` with `turnCoverage: TURN_INCLUDES_ALL_INPUT`, `inputAudioTranscription` for stop words and the log (steer mode only), and `outputAudioTranscription` for the log. Nothing else is sent until `setupComplete`.
- The microphone streams as `realtimeInput.audio` (`audio/pcm;rate=24000`). **No `activityStart` or `activityEnd` is ever sent**: with manual activity detection, the end of an activity starts a turn, and Gemini does not promise to order `realtimeInput` against `clientContent`. The person's audio since the last turn belongs to the next turn.
- **The client hears the person** with a loudness gate in the loop, after [echo cancellation](#echo-cancellation): 200 ms of chunks above about -34 dBFS RMS is the person starting to speak (barge-in), 600 ms below it is the person finished (ask). Echo the canceller misses is still a barge-in: until it has met a real room, use headphones or keep the speaker away from the microphone.
- A note (the stop, a job's outcome) is `clientContent` with `turnComplete: false`. An ask is `clientContent` with `turnComplete: true`, the only message that starts a turn. Gemini adds `clientContent` to the context in order, so the stop note is there before the model answers.
- Tool results go back as `toolResponse` with `scheduling: SILENT`, so they do not start a turn either; images as `inlineData` parts of a `clientContent` note.
- Gemini has no cancel. A stale or abandoned turn is dropped by the client, and the next `clientContent` interrupts it on the server.

| Server message | Loop event |
| --- | --- |
| `setupComplete` | The client starts sending. |
| `serverContent.inputTranscription` | Steer mode only: the person's words so far, added up until the turn they were input to ends; they open no turn. |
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
- `the_robots_own_voice_is_no_barge_in_but_the_person_over_it_is` (Gemini): the model speaks 1.2 s of synthetic voice and its echo over four paths comes back through the microphone, loud enough that every chunk would trip the gate: no barge-in, and the audio sent up is cancelled below half the gate's threshold. Then a person's voice on top of the echo (double talk): barge-in.
- `steer_a_stop_word_in_a_partial_transcript_stops_the_pick_at_once` (OpenAI, `--listen steer`): the person speaks during a pick, which keeps moving; transcription deltas `please st` + `op` stop it at once (confirmed hold, noted); the complete transcript stops nothing more. Also checked: the steer exception in the prompt and transcription in the session (and none in the session of a `--listen stop` run, in both barge-in tests).
- `steer_only_an_answer_to_the_person_clears_the_deadline` (OpenAI): while the person speaks during a pick, a runner note makes the loop ask; the person finishes, then the answer to that note completes without tools. It is stale, the deadline holds, and the pick is stopped on `steer timeout`.
- `input_transcription_is_set_up_only_for_steering` (both wires): the setup asks for input transcription only in steer mode.
- `steer_a_late_stop_word_with_no_job_running_cancels_nothing` (OpenAI): idle robot, the transcript "go to the bus stop" arrives while the model answers: nothing is cancelled and the answer's `pick` runs.
- `steer_small_talk_answered_in_time_lets_the_pick_finish` (OpenAI): small talk during a pick, the model answers without tools; after the deadline has passed the pick still moves and finishes, with no cancel.
- `steer_without_an_answer_by_the_deadline_stops_the_pick` (OpenAI): the model's answer never completes; at the deadline the pick is stopped (`steer timeout`), the open answer is cancelled and the model is asked again.
- `hardware_rejects_steer_before_model_or_driver_setup` (`src/main.rs`): `--hardware-ack --listen steer` is refused before any connection, with a chat model, `openai-realtime` and `gemini-live`.
- `src/aec.rs`: echo suppressed from a cold start and double talk passed through, at 16 kHz and 24 kHz.
- The wires on their own: turns matched to asks oldest first (unasked, interrupted and declined turns), withdrawn calls, binary and close frames, transcripts added up (OpenAI per item, Gemini per turn), and the loudness gate.
- `keys_go_only_over_wss_or_to_loopback`, `keys_go_only_in_a_header_over_wss_or_to_loopback`, `a_redirect_is_not_followed`: the transport guards above.

## Limits

- No `conversation.item.truncate` (OpenAI) or equivalent: after a barge-in the model's transcript still holds what it generated but the person never heard.
- With `--listen stop` there is no input transcription: the log records that the person spoke, not what they said.
- In steer mode the input transcription is the provider's, after the audio: a stop word acts later than the loudness or voice onset, and only as fast as the provider transcribes. The transcription model name for OpenAI is unverified against the real API.
- Audio is fixed at 24 kHz mono PCM16; the voice is the server default.
- Gemini Live: the loudness gate has fixed thresholds; with the echo canceller in front it is still a stand-in for the offline ear's Silero VAD. Whether `inputAudioTranscription` arrives while the person speaks or only with the model's turn is unverified. Whether Gemini handles audio without activity signals, `SILENT` tool results and non-blocking calls as its reference says is unverified until the first real run.
