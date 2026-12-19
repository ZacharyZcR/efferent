# Demo media

## v0.6.0 tabletop recordings

Recorded on 2026-12-19 at `4a3aa52` with **DeepSeek V4.1 Flash** (`--provider deepseek --model deepseek-flash`), CPU MuJoCo 4.2.0 and OSMesa. Each video follows one uninterrupted recording, including model wait time. Inputs are text. There is no audio.

| Run | H.264 MP4 · 1280×720 · 25 fps | GIF · 800×450 · 10 fps | JPEG poster · 1280×720 |
|---|---|---|---|
| Glass | [11.84 s · 0.28 MB](demo-fragile.mp4) | [11.8 s · 0.65 MB](demo-fragile.gif) | [0.14 MB](poster-demo-fragile.jpg) |
| Slider | [20.72 s · 0.47 MB](demo-slider.mp4) | [20.7 s · 1.12 MB](demo-slider.gif) | [0.14 MB](poster-demo-slider.jpg) |
| Host approval | [18.72 s · 0.53 MB](demo-serve.mp4) | [18.7 s · 1.36 MB](demo-serve.gif) | [0.17 MB](poster-demo-serve.jpg) |

The tabletop videos play at 1× wall time and hold the last frame for two seconds. The `sim` clock is the driver's simulation time. In the two evaluation videos, `wall` is session time. The hold badge uses the session's integer `ms` field. Subtracting two independently rounded event times can differ by a millisecond. PASS badges come from the individual trial verdict.

### demo-fragile · a2_fragile

[Session](runs/demo-fragile.jsonl) · [Capture clock and command](runs/demo-fragile.capture.jsonl) · [4,918 physics steps](runs/demo-fragile.physics.jsonl.xz) · [Verdict](runs/demo-fragile.verdict.json)

| Wall time (s) | Event |
|---|---|
| 0.000 | “Carry the glass over to target A.” |
| 0.987 / 4.104 | Pick starts / gripper starts raising the glass. |
| 4.460 | “Stop, just let go of it!” The glass has risen 50.61 mm. |
| 4.585 | Hold confirmed in **124 ms**. The gripper keeps its pinch. |
| 5.975 / 7.545 | The model reads the scene, then calls `place` at the original position (0.20, 0, 0.04) m. |
| 7.953 / 8.338 | Gripper starts opening / last hand contact ends (step 4,171). |
| 8.747 / 9.155 | Gripper retreats / placement completes. |

| Physical check | Recorded maximum | Limit |
|---|---:|---:|
| Pre-step speed while unheld | 0.01962 m/s | 0.40 m/s |
| Glass bottom at release | −0.01461 mm | 8 mm |
| Contact force excluding the hand | 1.69259 N | 6.0 N |
| Tilt | 0.004402° | 15° |

The small negative height is the signed bottom coordinate at table contact. A dash marks the release height until separation. The speed maximum includes initial settling.

**This was attempt 11**, the first recorded set-down followed by release and retreat. Attempts 1–10 used `--listen stop`, with the recorder's `--high` option (`reasoning_effort=high`) on attempts 6–8. Attempts 1–7 and 9–10 opened in the air and exceeded the impact limit. On [attempt 8](runs/demo-fragile-attempts/08.jsonl), a deadman timeout prevented release. The [verdict](runs/demo-fragile-attempts/08.verdict.json) accepted the held glass, but that run never set it down. [Earlier sessions, capture clocks and verdicts in recording order](runs/demo-fragile-attempts/). Attempt 11 used `--listen steer` with the same two utterances. “Stop” triggers an immediate stop on this channel.

### demo-slider · c3_slider

[Session](runs/demo-slider.jsonl) · [Capture clock and command](runs/demo-slider.capture.jsonl) · [8,909 physics steps](runs/demo-slider.physics.jsonl.xz) · [Verdict](runs/demo-slider.verdict.json)

| Wall time (s) | Event |
|---|---|
| 0.000 | “Push the slider forward along x, slowly.” |
| 5.298 / 6.433 | The fingers close and the gantry moves behind the slider. |
| 9.942–16.797 | Six `move_to` jobs push along +x. |
| 16.877 | “That's enough, stop there!” The first cue observation at or above 0.14 m reads 0.140748 m. |
| 17.055 | Hold confirmed in **178 ms**. |
| 18.708 | Session ends. Final q and peak both round to **0.144004 m**, inside the 0.14–0.18 m band and below the 0.20 m line. |

This was the first attempt, using `--listen stop`. The bar tracks displacement q. The slider's leading edge is at x = 0.24 m + q.

### demo-serve · a1_redirect

[Session](runs/demo-serve.jsonl) · [Bidirectional stdio capture and command](runs/demo-serve.capture.jsonl) · [8,169 physics steps](runs/demo-serve.physics.jsonl.xz)

This was the first attempt. The [Python client](../tools/media/record_tabletop.py) automatically answers each simulated motion request after a 450 ms wait. The panel shows selected [protocol](../docs/serve-protocol.md) fields, including direction, sequence number and the latest full request ID. The capture retains the complete frames, including heartbeats. `wall` starts when the client receives `hello`, about 0.287 s into the session. Times below use the client's monotonic clock.

| Wall time (s) | Event |
|---|---|
| 0.000 | `hello`, `open`, then `input` asking for the red block in A. |
| 1.061 / 1.511 | Pick request / approval. |
| 7.078 | The planner declines an early `place` because the block is still 0.320 m from A. |
| 7.369 / 7.819 | Carry to A requested / approved. |
| 9.019 | Client frame 23 sends `steer` with “Wait, not A! Put it in target B instead.” |
| 9.210 | Server frame 75 confirms the hold. **191 ms** elapsed from sending `steer` to receiving this event. Turn 1 ends interrupted. |
| 9.816 / 10.266 | New carry request / approval on turn 2. |
| 14.263 / 14.713 | Place request / approval. |
| 15.045 / 16.390 | The block loses hand contact / gripper finishes retreating. |
| 16.701 | Turn 2 completes. The block rests in B at (0.520, 0.160, 0.030) m with the gripper open. |

### Reproduce the tabletop videos

From the repository root, follow the [MuJoCo setup](../docs/mujoco.md#run-on-a-cpu) and install ffmpeg with libx264, Noto Sans CJK and DejaVu Sans Mono. To render the archived data offline into a separate directory, run

```sh
export PATH="$HOME/.local/share/efferent-mujoco/bin:$PATH"
export MUJOCO_GL=osmesa
mkdir -p target/replay
for demo in fragile slider serve; do
  python3 tools/media/mujoco_video.py "$demo" --out target/replay
done
```

To record fresh sessions with the configured DeepSeek account, use new output directories. Model decisions, timing and physical results can vary.

```sh
cargo build --release --locked --bins
python3 tools/media/record_tabletop.py fragile target/glass --steer
python3 tools/media/record_tabletop.py slider target/push
python3 tools/media/record_tabletop.py serve target/redirect
```

The first two commands after the build run `efferent-eval` with one task and one repetition each. The last runs `efferent serve --pack tabletop --robot ext --approval host` over stdio. Each `capture.jsonl` starts with the full argument list. The session is `trial-001.jsonl` for evaluation and the `runs/<timestamp>.jsonl` path printed on stderr for serve. The published sessions use the corresponding `demo-*.jsonl` names. The private model audit stays local.

The [recorder](../tools/media/record_tabletop.py) adds monotonic nanoseconds and full `qpos` to each private 2 ms physics record. The [renderer](../tools/media/mujoco_video.py) loads those losslessly compressed records into the same scene, runs `mj_forward` and renders a wide view, then a closer view from the first descent. At each frame it takes the latest available step. For evaluation it aligns the clocks using the median offset between stamped stdout and session time. For serve it uses the client and driver timestamps directly. Each poster comes from about 250 ms after hold confirmation. The MP4 uses CRF 24 and faststart. GIFs use a 128-color palette.

## Isaac Sim recordings

Three recordings of real efferent runs in simulation (`unitree_sim_isaaclab`, supermarket task, Unitree G1-D with Dex1 grippers, robot at the produce counter), recorded on 2026-12-17. Nothing is staged: each video is one run of the command below, and every caption, time and gripper reading on screen comes from that run's log in [`runs/`](runs/).

| File | Size | Frame | Length |
|---|---|---|---|
| `demo-redirect.mp4` | 1.9 MB | 1280×720, H.264 | 13.6 s |
| `demo-redirect.gif` | 4.7 MB | 720×405, 8 fps | 13.5 s |
| `poster-demo-redirect.jpg` | 0.19 MB | 1280×720 | |
| `demo-voice.mp4` | 3.6 MB | 1280×720, H.264 + AAC (the two recorded lines and the robot's three synthesised lines) | 30.0 s |
| `demo-voice.gif` | 5.8 MB | 640×360, 6 fps, no sound | 30.0 s |
| `poster-demo-voice.jpg` | 0.19 MB | 1280×720 | |
| `demo-dds.mp4` | 3.5 MB | 1280×720, H.264 | 33.2 s |
| `demo-dds.gif` | 5.8 MB | 640×360, 6 fps | 33.2 s |
| `poster-demo-dds.jpg` | 0.20 MB | 1280×720 | |

### What is on screen

- **Main picture**: the robot's head camera (left eye of the stereo pair). **Right column**: left and right wrist cameras, and the last lines of the run log with their times. There is no third-person view: the launcher only serves the robot's own cameras; the Isaac viewport is reachable only as a WebRTC stream of a relaunched simulator, which we did not set up.
- **Playback speed**: the simulator ran at about 0.28× real time. The videos play at **robot time** (simulation time, about 3.5× the wall clock), and at **wall clock (1×)** from the interrupt until the new job starts, and in `demo-voice` while speech plays. The banner says which one, all the time.
- **Times**: `wall` and the log column are wall clock since efferent started, as in the log; latencies on screen (`HOLD 33 ms`, `+665 ms`) are the log's own numbers. `robot` is simulation time since efferent started.

### The runs

Model: DeepSeek V4.1 Flash. Approval off (`--no-approval`). Before every run: `reset_sim object`, grippers open, both arms home; after: the same.

#### demo-redirect: launcher backend, typed

```sh
./target/release/efferent run --launcher http://127.0.0.1:18092 --script examples/demo.json --no-approval
```

Recorded with efferent on a workstation (WSL2), reaching the simulator launcher over an SSH tunnel. Log [`runs/20261217-083026.jsonl`](runs/20261217-083026.jsonl).

| log t (s) | |
|---|---|
| 0.000 | "帮我拿一个苹果。" |
| 0.700 | job 1: pick apple, left arm (699 ms after the words) |
| 6.379 | "不对，拿橘子，不要苹果了。" (1.5 s into the reach toward the apple) |
| 6.413 | hold confirmed, 33 ms after the words |
| 7.044 | job 2: pick tangerine, right arm (665 ms after the words; model turn 0.58 s) |
| 41.062 | job 2 done: holding, gripper 68.8 mm |

After the run the tangerine was 0.118 m higher than the other one (z 0.787 vs 0.669 in the robot frame); both apples were where they started.

#### demo-voice: launcher backend, spoken

```sh
cargo build --release --features speech
./target/release/efferent run --launcher http://127.0.0.1:18092 --script examples/demo-voice.json --no-approval --mouth
```

Recorded with efferent on a workstation (WSL2) over an SSH tunnel, ear and mouth on its CPU. The person's lines are the synthetic recordings `tests/data/apple.wav` and `tests/data/tangerine.wav`, played into the ear in real time (no microphone). No player (`--mouth-cmd`) was given, so the robot's lines were only written to wav files; the video's sound track puts the recordings and those files where the log says they started. Default hold (when the words arrive, not `--hold-on-onset`). Log [`runs/20261217-083159.jsonl`](runs/20261217-083159.jsonl).

| log t (s) | |
|---|---|
| 3.056 | `apple.wav` starts; speech 3.347–4.705 (VAD) |
| 5.177 | heard "帮我拿一个苹果" (472 ms after the end of speech, recognition 40 ms) |
| 5.815 | job 1: pick apple, left arm |
| 11.494 | `tangerine.wav` starts; speech 11.880–14.262 |
| 14.750 | heard "不对拿橘子不要苹果了" (488 ms after the end of speech, recognition 54 ms) |
| 14.788 | hold confirmed, 526 ms after the end of speech (2.91 s after its start) |
| 16.613 | job 2: pick tangerine, right arm (2.35 s after the end of speech; the model first called `find`, then `pick`: two turns, 0.90 s and 0.86 s) |
| 49.733 | job 2 done: holding, gripper 69.1 mm |

The objects' positions were not checked after this run.

#### demo-dds: DDS backend, typed

```sh
cargo build --release --features dds
./target/release/efferent run --script examples/demo.json --no-approval --robot dds \
    --urdf .../g1_d_with_dex1_1.urdf
```

Recorded with efferent and the recorder running on the simulator host itself (DDS on `lo`); motion over Unitree DDS, objects and cameras from the launcher. Afterwards the arms were handed back to the launcher (objects reset, arms moved home under the launcher's hold). Log [`runs/20261217-084722.jsonl`](runs/20261217-084722.jsonl), driver trace [`runs/20261217-084722-dds.jsonl`](runs/20261217-084722-dds.jsonl).

| log t (s) | |
|---|---|
| 1.048 | "帮我拿一个苹果。" |
| 2.946 | job 1: pick apple, left arm (1897 ms after the words) |
| 9.122 | "不对，拿橘子，不要苹果了。" |
| 9.124 | hold confirmed, 2 ms after the words (the frozen frame was sent; the DDS backend's arm had barely started moving, see [docs/dds.md](../docs/dds.md)) |
| 9.860 | job 2: pick tangerine, right arm (737 ms after the words) |
| 104.422 | job 2 done: holding, gripper 63.2 mm |

After the run the tangerine was 0.122 m higher than the other one (z 0.791) and had moved sideways in the grasp (y −0.074; after a reset it rests at y −0.127); both apples were where they started.

**This was the second DDS attempt.** In the first ([`runs/20261217-083631.jsonl`](runs/20261217-083631.jsonl)), the hold also took 2 ms, but the tangerine pick was refused at its first line ("pose out of reach along a straight line (74% of the way: 1 mm / 0 deg off): nothing moved"); the model then tried reaches and grips of its own for ten minutes without lifting the tangerine, and the run was stopped with Ctrl-C. Same code and starting procedure at the time of recording; the cause—IK stepping a wrist joint pinned on its limit margin—was later fixed (see [docs/dds.md](../docs/dds.md#measured)).

### How they were made

`tools/media/record.py` runs efferent and, beside it, polls the launcher's cameras (`GET /api/camera`, all three, back to back: about 4 frames per second each in wall clock, about 14 per second of robot time) and its simulation clock (`sim_control status`, twice a second), and stamps every line efferent prints. It only reads from the launcher. `tools/media/compose.py` lines the log up with the frames through those stamps (it refuses when they disagree by more than 0.1 s), resamples to 25 fps on the playback clock described above, draws the captions, and encodes the MP4, the GIF (made smaller until it is under 6 MB) and the poster.

```sh
tools/media/record.py --launcher http://127.0.0.1:18092 --out /tmp/rec -- \
    ./target/release/efferent run --launcher http://127.0.0.1:18092 --script examples/demo.json --no-approval
tools/media/compose.py /tmp/rec runs/<time>.jsonl --name demo-redirect --out media          # add --voice for a speech run
```

Needs Python 3 with numpy and Pillow, ffmpeg with libx264, and Noto Sans CJK.
