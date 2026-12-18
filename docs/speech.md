# Speech in and out

Optional, offline, CPU only. Built with `cargo build --release --features speech`; the default build does not include it.

```
 microphone / wav ──▶ AEC ──▶ Silero VAD ──▶ Paraformer-zh ──▶ session (said)
                       ▲           └──── voice onset (--hold-on-onset) ──▶ hold
                       │ playback reference
 speaker ◀── mouth: MeloTTS ◀── model's say
```

## Interrupt means hold, whatever was said

The session holds the robot on **any** utterance, before it looks at the words. A misrecognised "停下" still stops the motion; recognition errors only affect the plan the model makes afterwards. The words matter for what happens next, not for whether the robot stops.

The ear decides that an utterance exists (voice activity), not what it means. An utterance the ear drops on purpose (the robot's own echo, see below) does not hold the robot.

## End of speech

An utterance ends after `--vad-silence` seconds of silence (default 0.4). This wait is most of the time from the end of speech to the text reaching the runtime; recognition itself takes 30–80 ms. At 0.3 s, a pause at a comma split one sentence into two in our tests.

The VAD threshold is 0.4 rather than Silero's usual 0.5: at 0.5 the first syllable of a second utterance in a continuous stream was clipped ("不对…" heard as "对…").

## Hold on voice onset (`--hold-on-onset`, off by default)

With this flag the ear reports a voice as soon as it starts (about 0.2 s into it, before the words are known) and the session holds the robot then: it abandons the model turn, hushes the mouth and stops the motion. The words come later and the model plans with them as usual; the note to the model still says what was stopped.

Why it is allowed: a hold is the safe direction. A false trigger (a cough, a door, another person) costs a pause, not a wrong motion.

Why it is off by default: every cough stops the robot, which looks nervous in a demo. Try it in the room first.

So that a false trigger never leaves the robot frozen:

- The ear always closes an onset with an utterance, even an empty one when no words were recognised. On an empty utterance the session tells the model: *the person started to speak but no words were recognised; your pick was stopped and the arms hold; decide whether to continue.* The model can resume or wait.
- If nothing closes the onset within 15 s (the ear died), the session tells the model the same thing, marked `(timeout)`.
- If the onset interrupted nothing (no motion, no model turn), the model is not woken.

During playback, `filter` allows an onset when the VAD detects speech and the echo canceller detects independent sound over a learned echo path. Without this evidence it waits for the words. Mode `off` suppresses overlapping onsets and `on` trusts the VAD alone.

## The robot talking while the person talks

The mouth records its words and playback times. For utterances without an onset hold, the ear checks the words against speech overlapping the utterance, including a 0.5 s echo tail.

| `--barge-in` | Speech that overlaps the robot's voice |
|---|---|
| `filter` (default) | Dropped as echo if most of its characters occur in the robot's line (logged as `heard` with `"dropped": "echo"`); anything else is a person and interrupts. |
| `off` | Dropped. The person cannot interrupt while the robot talks. |
| `on` | Kept. For a headset or a directional microphone. |

When the person speaks, the mouth stops at once and drops what it had queued.

## Acoustic echo cancellation

When a player starts, the mouth shares a 16 kHz mono copy of the synthesized line. The ear reads the reference at the capture timestamp, before recognition delays can affect alignment. A hush truncates the reference at the estimated playback position. Already played samples can still produce delayed echoes. With no reference or remaining tail the samples pass through unchanged. File-only synthesis supplies no acoustic reference.

A pure Rust sparse block NLMS filter estimates up to 16 paths in a 128 ms reference ring. Each 512-sample block uses pre-emphasized correlation to select delays, then subtracts the predicted echo from the original audio before VAD and ASR. If the strongest path explains too little of the remaining signal, double-talk detection freezes adaptation. Text matching remains a fallback and can still discard similar words.

Playback timing is estimated from the player launch time. For a known 180 ms round trip, try `--aec-delay-ms 150` to search 150–278 ms (default 0–128 ms). Large latency changes, clock drift, clipping, long reverberation and simultaneous speech before convergence can defeat this linear filter. Try the room with `--robot sim` first.

## Audio sources

Every source delivers 16 kHz mono audio to the ear, chunk by chunk, when a microphone would.

- `--ear-wav FILE`: a recording, played into the ear in real time (any sample rate; resampled).
- `--ear-cmd CMD`: a shell command that writes 16 kHz mono signed 16-bit little-endian PCM to stdout.
  - Linux ALSA with `arecord -q -t raw -f S16_LE -r 16000 -c 1`
  - Linux PulseAudio or PipeWire's Pulse server with `parecord --raw --format=s16le --rate=16000 --channels=1 --latency-msec=32`
  - Native PipeWire with `pw-record --rate 16000 --channels 1 --format s16 -`
  - macOS (untested) with `ffmpeg -nostdin -loglevel error -f avfoundation -i ":0" -ac 1 -ar 16000 -f s16le -` (`:0` is the first audio input; list devices with `ffmpeg -f avfoundation -list_devices true -i ""`)
- `"wav"` steps in a `--script`: a recording played into the ear at a scripted moment, for replaying a demo.

The mouth writes each line to `runs/<time>-say/say-N.wav`. With `--mouth-cmd` it also plays it: `paplay` on Linux, `afplay` on macOS. Without a player it only writes the file and stays "speaking" for the length of the audio.

### Checking loopback

To check the command pipe without audio hardware, run the following from the repository root with the speech models installed.

```sh
efferent listen --hold-on-onset --ear-cmd 'ffmpeg -nostdin -loglevel error -re -i tests/data/stop.wav -ac 1 -ar 16000 -f s16le -'
```

For a live check, add `--ear-cmd '<capture command>' --mouth-cmd paplay --hold-on-onset --barge-in filter` to a configured `efferent run --robot sim` session. Use `aplay -q` for ALSA or `afplay` on macOS. Choose the microphone input and a foreground player that exits when playback ends. Ask for a long spoken update during a pick. Check for zero `onset` events while listening silently, then repeat and speak over the update. Look for a `hold` with `by=onset` and `stopped.confirmed=true`.

The model-free four-path test measured **53.3 dB ERLE** after eight frames. In a [separate paired replay](speech-bench.md#paired-acoustic-replay) with MeloTTS, Silero v5 and Paraformer, the echo-only recording measured **34.1 dB ERLE** with zero false barge-ins. With `--hold-on-onset`, double-talk holds went from **0/1** with text filtering alone to **1/1** with AEC (244 ms). Both runs had zero false barge-ins. The recognizer still misheard the requested object. These are synthetic room simulations. Physical speaker/microphone pairs and macOS hardware remain untested.

## Timestamps in the log

| Event | Fields |
|---|---|
| `heard` (ear) | `speech_start`, `speech_end`: the VAD's segment, on the log clock. `endpoint`: when the VAD closed it. `asr_ms`. `dropped`: why it was not passed on. |
| `onset` | `detected`: when the VAD reported a voice. |
| `person` | `speech_start`, `speech_end`; `after_end_ms`: end of speech → text reached the session; `onset_hold_ms`: start of speech → hold confirmed, when the hold came from the onset. |
| `hold` | `ms`: end of speech → hold confirmed (from the text arriving, for typed text). `from_start_ms`: start of speech → hold confirmed. For an onset hold, `from_onset_ms`. |
| `start` | `since_utterance_ms`: end of speech → the new job started. |
| `speak` (mouth) | `synth_ms`, `audio_s`, `wav`. `hushed` when cut off. |

`speech_end` is the VAD's estimate, not a measurement of the sound.

`efferent speech-bench` replays recordings with known speech onsets and measures onset → hold and false barge-ins from these events; see [speech-bench.md](speech-bench.md).

## Models

Fetched by `scripts/fetch-speech-models.sh` from the [sherpa-onnx releases](https://github.com/k2-fsa/sherpa-onnx/releases) and checked against pinned sha256 sums (about 420 MB on disk). Not in this repository.

| Part | Model | Size | Licence |
|---|---|---|---|
| Voice activity | Silero VAD v5 (`silero_vad_v5.onnx`) | 2.3 MB | MIT |
| Recognition | Paraformer-large zh, int8 (`sherpa-onnx-paraformer-zh-2023-09-14`), from FunASR / ModelScope `damo/speech_paraformer-large-vad-punc_asr_nat-zh-cn-16k-common-vocab8404` | 230 MB | See below |
| Speech | MeloTTS zh_en (`vits-melo-tts-zh_en`), from myshell-ai/MeloTTS | 183 MB | MIT |

**Recognition licence.** The ModelScope page of this model says Apache License 2.0. FunASR's [MODEL_LICENSE](https://github.com/modelscope/FunASR/blob/main/MODEL_LICENSE) (v1.1) claims all FunASR model weights and their derivatives, including fine-tuned ones. We follow the stricter one. In short: use, copying, modification and sharing are allowed, commercial use is not excluded; you must credit the source and authors and keep the model names; the licence ends automatically for anyone who disparages the software without grounds; the licence may be revised and continued use means accepting the revision; the model comes with no warranty.

### Why these

Measured on 96 synthetic utterances (12 short commands such as 停下, 停, 等一下, 别动, 不对是橘子不是苹果, in 8 synthetic voices), segmented by the same VAD:

| Recogniser | Character error rate | "停…" lines starting with 停 | Decode time per utterance (p50) |
|---|---|---|---|
| Paraformer-large zh int8 (chosen) | 8.8% | 23/32 | 39 ms |
| SenseVoice small int8 (FunAudioLLM, 2024-07-17) | 9.8% | 23/32 | 41 ms |
| SenseVoice small int8 (WSYue Cantonese fine-tune, 2025-09-09) | 14.2% | 13/32 | 42 ms |
| Paraformer small zh int8 | 9.2% | 21/32 | 17 ms |

Streaming transducers (X-ASR zh-en 160 ms, zipformer zh 2025-06-30) with their own endpoint rules took 0.6–1.5 s after the end of speech to finalise and split sentences at commas, so the endpoint is left to the VAD. TEN VAD dropped the first characters of utterances. Matcha (Baker) and Piper (xiao_ya) synthesise faster than MeloTTS but are trained on data licensed for non-commercial use only; Kokoro v1.1 took 0.4–1.2 s per short line on CPU.

The test voices are synthetic: one-syllable commands like "停！" are poorly synthesised, which inflates the errors on them. Real speech through a real microphone has not been measured yet.

### Cloud alternatives (not integrated, not measured)

Alibaba Cloud Model Studio (Paraformer / Fun-ASR realtime, CosyVoice), Volcano Engine (Doubao streaming ASR and TTS), iFlytek realtime transcription, OpenAI Realtime. They also end an utterance on silence and add a network round trip, so they would not reach the runtime sooner; they may recognise better in noise. They need a key, a network and money.

## Build notes

The `sherpa-onnx` crate downloads a prebuilt static library from its GitHub releases during the build (Linux x64/aarch64, macOS x64/arm64). Its downloader does not support SOCKS proxies: unset `ALL_PROXY`/`all_proxy` and use an HTTP proxy, or point `SHERPA_ONNX_LIB_DIR` at an unpacked library.
