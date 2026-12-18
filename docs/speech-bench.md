# Speech interrupt benchmark

`efferent speech-bench` replays recordings into the ear while the simulated robot picks, and measures from the session log:

- how fast a person's voice holds the robot (speech onset → hold confirmed),
- how often noise or the robot's own voice holds it by mistake (false barge-ins).

It runs offline and unattended, on the CPU, with the same ear (Silero VAD + Paraformer) and session as `efferent run`. Built with `--features speech`; the models come from `scripts/fetch-speech-models.sh` (see [speech.md](speech.md)).

```
efferent speech-bench --manifest tracks/manifest.json [--out runs/bench] [--hold-on-onset] [--vad-silence 0.4] [--barge-in filter] [--aec-delay-ms 0] [--models DIR]
```

The ear flags mean the same as for `efferent run`. Results go to `--out` (default `runs/speech-bench-<time>/`): one session log per track (`NN-<wav name>.jsonl`) and `summary.json`. A table is printed at the end.

## Manifest

A JSON list of tracks. Paths are relative to the manifest.

```json
[
  {"wav": "stop.wav", "onset_s": 1.13},
  {"wav": "fan.wav"},
  {"wav": "robot-ok.wav", "robot": {"text": "好的，我去拿苹果。", "from_s": 0.5, "to_s": 2.29}},
  {"wav": "redirect-over-robot.wav", "onset_s": 1.39, "robot": {"wav": "dry-robot.wav", "text": "我正在拿苹果，请稍等一下。", "from_s": 0.3, "to_s": 2.59}}
]
```

| Field | Meaning |
|---|---|
| `wav` | 16 kHz mono 16-bit PCM wav. Other formats are refused, not resampled: `ffmpeg -i IN -ar 16000 -ac 1 -c:a pcm_s16le OUT.wav`. |
| `onset_s` | Seconds into the recording where the person starts to speak. Leave it out when no person speaks. |
| `robot` | The robot's speaker plays `text` from `from_s` to `to_s` (seconds into the recording); the recording holds what the microphone picked up. The ear's echo filter is told the robot said `text` during that window, as the mouth would tell it. |
| `robot.wav` | Optional dry speaker PCM, same WAV format as `wav`, relative to the manifest. Its first sample plays at `from_s`. Playback ends at EOF or `to_s`, whichever comes first. |

To compare AEC with text filtering, run the same microphone tracks twice in separate output directories. Omit only `robot.wav` in the text run. Keep `robot.text`, the time window, `--barge-in filter` and the onset setting identical. The microphone recording must already include the echo. Supply the original speaker signal before room effects as the reference. Use `--aec-delay-ms` to offset the 128 ms search window for a known device delay.

Tracks fall into three groups: `voice` (has `onset_s`), `echo` (has `robot` but no `onset_s`), `noise` (neither).

## How a track runs

1. A fresh session: the simulator (`--robot sim`, supermarket scene, wall clock), a scripted model, no approval. The model is asked to pick the apple.
2. As soon as the pick is moving, the recording is played into the ear in 32 ms chunks (one Silero window), each when it would have arrived from a microphone, then 1 s of silence.
3. The ear's utterances and onsets reach the session exactly as in `efferent run`: the session holds the robot, hushes the mouth and asks the model again. The scripted model answers everything but the pick request with "好的。".
4. When the ear has closed and the session has handled everything it heard, the track ends (`track_end` in the log) and the pick is stopped if nothing stopped it.

A track takes the length of its recording plus about 1.5 s, plus loading the models. Keep recordings shorter than a pick (about 15 s in the simulator) so a late voice still finds the robot moving.

## Metrics

Everything is read from the session log between the `track` and `track_end` events.

| Metric | Definition |
|---|---|
| `hold_ms` | From `onset_s` to the first `hold` event (by `onset` or `person`) the robot confirmed. It includes voice detection, recognition when the hold waits for the words, and the stop. `null` when the voice never held the robot. |
| `false_barge_in` | Interrupts the session acted on that no person made: every `onset` or `person` event in a track without `onset_s`, those before `onset_s` otherwise. An onset and the utterance that closes it count once. |
| `held` | Per group: tracks with `onset_s` whose voice held the robot. |
| `hold_ms_p50`, `hold_ms_p90` | Nearest-rank percentiles of `hold_ms` over the tracks that held. |
| `erle_db` | Echo return loss enhancement for echo-only tracks with `robot.wav`. Computed as 10 log₁₀(Σ mic² / Σ clean²) over the full recording including startup and background noise. Null for double-talk, missing references or zero energy in either signal. |
| `heard` | Per track: what the ear recognised, and why it dropped it (`echo`, `no words`, `robot speaking`). |

`summary.json` holds the ear settings, the per-group figures and every track.

## Tests without models

`cargo test --features speech speech::bench` runs the whole path, wav bytes → ear → session → simulator, with stand-ins for Silero and Paraformer (`ear::Vad`, `ear::Asr`): voice is any loud chunk, and every utterance is recognised as fixed words. The recordings are synthesised in memory. The tests cover a voice holding the robot, quiet noise not barging in and a loud bang barging in with `--hold-on-onset`, the robot's own voice dropped as echo, and a person talking over the robot still holding it. No model files and no audio files are needed.

The acoustic loopback test adds 160 ms of device latency, four room paths and low-level noise. It checks that continuous playback produces no voice onset or utterance, then checks a confirmed onset hold of the active pick during double-talk. `cargo test --features speech speech::aec` also checks convergence, near-end waveform error, frozen weights and bit-exact pass-through.

## Text-only baseline

17 synthetic tracks: Chinese commands spoken by MeloTTS (停下, 等一下, 别动, 不对是橘子不是苹果, …) at different speeds and start times, two of them over pink noise; white, pink and brown noise, noise bursts and a beep; the robot's lines through a simulated room (a delay and three reflections); and one person talking over the robot. Silero VAD v5 and Paraformer-large zh int8 on an x86-64 CPU, `--vad-silence 0.4`, `--barge-in filter`.

| | voice held | `hold_ms` p50 | p90 | false barge-ins (noise, echo) |
|---|---|---|---|---|
| `--hold-on-onset` | 8/9 | 219 | 289 | 0, 0 |
| default (hold on the words) | 8/9 | 1025 | 2802 | 0, 0 |

Without `--hold-on-onset` the hold waits for the end of the utterance, so `hold_ms` grows with its length (a 2.4 s sentence: 2.8 s).

The one miss is the person talking over the robot: the VAD joined "不对，拿橘子" and the robot's echo into one utterance, which read like the robot's line ("我正在拿苹果对您稍等一下") and was dropped as echo. The 8/9 figure belongs to this text-only suite.

## Paired acoustic replay

A separate two-track CPU run used Silero v5, Paraformer-large zh int8, `--barge-in filter` and `--vad-silence 0.4`. MeloTTS spoke “我正在拿苹果，请稍等一下。” at 0.30 s. The simulated microphone received four delayed copies (sample delay, gain) at (640, 0.60), (723, 0.18), (861, −0.11) and (1100, 0.08), plus Gaussian noise with standard deviation 0.0001. The second track added “不对，拿橘子。” at half amplitude with onset at 1.39 s. Each run used the same two 3 s microphone recordings.

| Playback reference | Hold trigger | Voice held | Hold latency | Echo ERLE | False barge-ins (echo, voice) |
|---|---|---|---|---|---|
| Text only | Onset enabled | 0/1 | — | — | 0, 0 |
| Text only | Words | 0/1 | — | — | 0, 0 |
| Text + PCM | Onset enabled | 1/1 | 244 ms | 34.1 dB | 0, 0 |
| Text + PCM | Words | 1/1 | 1790 ms | 34.1 dB | 0, 0 |

With text alone the ear dropped “我正在拿苹果对你稍等一下” as echo. With PCM the echo-only track produced no speech segments. On the overlap track, the simulator confirmed cancellation of the active pick, but Paraformer returned “不对打句子”. This tests stopping, and leaves command recognition and replanning accuracy open.

The recordings are synthetic. No physical speaker or microphone, real human voice or macOS host was tested.
