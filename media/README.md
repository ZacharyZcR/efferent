# Demo media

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

## What is on screen

- **Main picture**: the robot's head camera (left eye of the stereo pair). **Right column**: left and right wrist cameras, and the last lines of the run log with their times. There is no third-person view: the launcher only serves the robot's own cameras; the Isaac viewport is reachable only as a WebRTC stream of a relaunched simulator, which we did not set up.
- **Playback speed**: the simulator ran at about 0.28× real time. The videos play at **robot time** (simulation time, about 3.5× the wall clock), and at **wall clock (1×)** from the interrupt until the new job starts, and in `demo-voice` while speech plays. The banner says which one, all the time.
- **Times**: `wall` and the log column are wall clock since efferent started, as in the log; latencies on screen (`HOLD 33 ms`, `+665 ms`) are the log's own numbers. `robot` is simulation time since efferent started.

## The runs

Model: DeepSeek V4.1 Flash. Approval off (`--no-approval`). Before every run: `reset_sim object`, grippers open, both arms home; after: the same.

### demo-redirect: launcher backend, typed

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

### demo-voice: launcher backend, spoken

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

### demo-dds: DDS backend, typed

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

## How they were made

`tools/media/record.py` runs efferent and, beside it, polls the launcher's cameras (`GET /api/camera`, all three, back to back: about 4 frames per second each in wall clock, about 14 per second of robot time) and its simulation clock (`sim_control status`, twice a second), and stamps every line efferent prints. It only reads from the launcher. `tools/media/compose.py` lines the log up with the frames through those stamps (it refuses when they disagree by more than 0.1 s), resamples to 25 fps on the playback clock described above, draws the captions, and encodes the MP4, the GIF (made smaller until it is under 6 MB) and the poster.

```sh
tools/media/record.py --launcher http://127.0.0.1:18092 --out /tmp/rec -- \
    ./target/release/efferent run --launcher http://127.0.0.1:18092 --script examples/demo.json --no-approval
tools/media/compose.py /tmp/rec runs/<time>.jsonl --name demo-redirect --out media          # add --voice for a speech run
```

Needs Python 3 with numpy and Pillow, ffmpeg with libx264, and Noto Sans CJK.
