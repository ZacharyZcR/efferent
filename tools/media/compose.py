#!/usr/bin/env python3
"""Turn a recording from record.py and efferent's run log into an MP4, a GIF
and a poster.

    tools/media/compose.py /tmp/rec runs/20261217-081500.jsonl --name demo-redirect --out media

Every caption comes from the run log of that run (its times are wall clock
since efferent started). Playback runs at robot time (simulation time), except
around an interrupt and while speech plays, which run at wall clock (1x); the
frame always says which. Needs numpy, Pillow and ffmpeg.
"""

import argparse
import json
import re
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1280, 720
FPS = 25
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
SC = 2  # Simplified Chinese face inside the collection
GLOSS = {  # the script's lines, as the README translates them
    "帮我拿一个苹果。": "Bring me an apple.",
    "不对，拿橘子，不要苹果了。": "No, the tangerine, not the apple.",
}
AUDIO_RATE = 24000


def font(size, bold=False):
    return ImageFont.truetype(BOLD if bold else FONT, size, index=SC)


def jsonl(path):
    return [json.loads(l) for l in Path(path).read_text().splitlines() if l.strip()]


def clip(text, n):
    text = " ".join(text.split())
    return text if len(text) <= n else text[: n - 1] + "…"


class Run:
    """The recording and the run log on one wall clock."""

    def __init__(self, rec: Path, log: Path, root: Path):
        self.root = root
        self.events = jsonl(log)
        stamps = [(s["w"], float(m.group(1))) for s in jsonl(rec / "stdout.jsonl") if "line" in s
                  for m in [re.match(r"\[\s*([\d.]+)\]", s["line"])] if m]
        # printing only ever comes after the event, so the smallest gap is the offset
        self.off = min(w - t for w, t in stamps)
        spread = max(w - t for w, t in stamps) - self.off
        if spread > 0.1:
            raise SystemExit(f"stdout and the log disagree by {spread:.3f} s: did a clock step during the recording?")
        sim = jsonl(rec / "sim.jsonl")
        self.sw = np.array([s["w"] for s in sim])
        self.ss = np.array([s["sim_time"] for s in sim])
        self.frames = {}
        for f in jsonl(rec / "frames.jsonl"):
            self.frames.setdefault(f["cam"], []).append(((f["t0"] + f["t1"]) / 2, rec / "frames" / f["cam"] / f"{f['i']:05d}.jpg"))
        for v in self.frames.values():
            v.sort()
        self.mid = {c: np.array([m for m, _ in v]) for c, v in self.frames.items()}
        self.t_end = self.events[-1]["t"]
        self.backend = self.events[0].get("robot", "launcher")
        self.rtf = (self.sim(self.wall(self.t_end)) - self.sim(self.wall(0))) / self.t_end

    def wall(self, t):
        return t + self.off

    def sim(self, w):
        return float(np.interp(w, self.sw, self.ss))

    def frame(self, cam, w):
        i = max(0, int(np.searchsorted(self.mid[cam], w, "right")) - 1)
        return self.frames[cam][i][1]

    def find(self, kind, **match):
        return [e for e in self.events if e["kind"] == kind and all(e.get(k) == v for k, v in match.items())]


def wav_seconds(path):
    out = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(path)],
                         capture_output=True, text=True, check=True).stdout
    return float(out)


def sounds(run: Run):
    """(log t, seconds, wav path) of everything audible: wavs played into the ear, the mouth's lines."""
    out = [(e["t"], wav_seconds(run.root / e["wav"]), run.root / e["wav"]) for e in run.find("play")]
    for e in run.find("speak"):
        if not e.get("wav"):
            continue
        cut = [h["t"] for h in run.find("hushed", n=e["n"])]
        seconds = min([e["audio_s"]] + [c - e["t"] for c in cut])
        out.append((e["t"], seconds, run.root / e["wav"]))
    return out


def realtime_windows(run: Run, with_audio: bool):
    """Log-time spans played at wall clock: interrupt → new job running, and speech when there is audio."""
    spans = []
    holds = run.find("hold")
    for h in holds:
        person = max((e["t"] for e in run.find("person") if e["t"] <= h["t"]), default=h["t"])
        start = min((e["t"] for e in run.events if e["kind"] in ("pick", "start") and e["t"] > h["t"]), default=h["t"] + 1)
        spans.append((person - 0.3, start + 0.4))
    if with_audio:
        spans += [(t - 0.2, t + s + 0.2) for t, s, _ in sounds(run)]
    spans.sort()
    merged = []
    for a, b in spans:
        if merged and a <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], b))
        else:
            merged.append((a, b))
    return merged


class Clock:
    """Output video time ↔ log time: robot time, except wall clock inside the realtime windows."""

    def __init__(self, run: Run, t0, t1, windows):
        self.t = np.arange(t0, t1, 0.005)
        rt = np.zeros_like(self.t, dtype=bool)
        for a, b in windows:
            rt |= (self.t >= a) & (self.t < b)
        self.rt = rt
        sim = np.array([run.sim(run.wall(t)) for t in self.t])
        step = np.where(rt[:-1], np.diff(self.t), np.diff(sim))
        self.out = np.concatenate([[0.0], np.cumsum(np.maximum(step, 1e-6))])

    def log_t(self, out_t):
        return float(np.interp(out_t, self.out, self.t))

    def out_t(self, t):
        return float(np.interp(t, self.t, self.out))

    def realtime(self, t):
        return bool(self.rt[min(len(self.rt) - 1, max(0, int(np.searchsorted(self.t, t)) - 1))])

    @property
    def length(self):
        return float(self.out[-1])


def skill_of(run, job):
    start = next(e for e in run.events if e["kind"] in ("pick", "start") and e.get("job") == job)
    return start.get("skill", "pick"), start


def object_of(run, job):
    """The object a job's pick was asked for, from the model's tool call before it."""
    _, start = skill_of(run, job)
    calls = [c for e in run.events if e["kind"] == "model" and e["t"] <= start["t"] for c in e.get("calls", [])
             if c[0] == "pick"]
    return json.loads(calls[-1][1]).get("object", "?") if calls else "?"


def what(run, job):
    """'pick tangerine', 'home left arm'."""
    skill, _ = skill_of(run, job)
    return f"pick {object_of(run, job)}" if skill == "pick" else f"{skill} {arm_of(run, job)} arm"


def arm_of(run, job):
    tool = [e for e in run.events if e["kind"] == "tool" and f"(job {job})" in e.get("out", "")]
    m = re.search(r'"arm":"(\w+)"', tool[0]["out"]) if tool else None
    return m.group(1) if m else "?"


def describe(run, e, voice):
    """One line for the event panel, numbers as the log has them; None to leave it out."""
    k = e["kind"]
    if k == "person":
        extra = ""
        return f'person: "{clip(e["text"], 12)}"{extra}'
    if k == "play":
        return "recording plays into the ear"
    if k == "model":
        calls = ", ".join(f"{n}({','.join(map(str, json.loads(a).values()))})" for n, a in e.get("calls", []) if n != "say")
        return f"model {e['s']:.2f} s" + (f" → {calls}" if calls else (f': "{clip(e["text"], 10)}"' if e.get("text") else ""))
    if k in ("pick", "start"):
        return f"job {e['job']}: {what(run, e['job'])} (+{e['since_utterance_ms']} ms)"
    if k == "say":
        return f'say: "{clip(e["text"], 12)}"'
    if k == "progress" and e["status"] == "started":
        return f"job {e['job']} · {e['phase']}"
    if k == "hold":
        return f"HOLD {e['ms']} ms" + (" after speech end" if voice else " after the words")
    if k == "stale":
        return f"job {e['job']} {e['outcome'].get('outcome', '')}, exited"
    if k == "job":
        o = e["outcome"]
        g = (o.get("result") or {}).get("gripper") or {}
        if o.get("outcome") == "done" and g and skill_of(run, e["job"])[0] == "pick":
            return f"job {e['job']} done: {'holding' if g.get('holding') else 'not holding'} {g['measured_m'] * 1000:.1f} mm"
        return f"job {e['job']} {o.get('outcome')}"
    if k == "speak":
        return f'mouth: "{clip(e["text"], 10)}" {e["audio_s"]} s'
    if k == "hushed":
        return "mouth hushed"
    if k == "end":
        return "session end"
    return None


def status_line(run, t, voice):
    """What the robot is doing at log time t, from the latest event that says so."""
    s = ""
    for e in run.events:
        if e["t"] > t:
            break
        k = e["kind"]
        if k == "person" and not s:
            s = "thinking…"
        elif k in ("pick", "start"):
            skill, _ = skill_of(run, e["job"])
            new = "new plan: " if e["job"] > 1 and skill == "pick" else ""
            s = f"{new}pick {object_of(run, e['job'])} ({arm_of(run, e['job'])} arm)" if skill == "pick" else what(run, e["job"])
        elif k == "progress" and e["status"] == "started":
            s = re.sub(r" · .*", "", s) + f" · {e['phase']}"
        elif k == "hold":
            s = f"HOLD {e['ms']} ms · replanning…"
        elif k == "job" and e["outcome"].get("outcome") == "done" and skill_of(run, e["job"])[0] == "pick":
            g = e["outcome"]["result"]["gripper"]
            s = f"done · {object_of(run, e['job'])} {'held' if g['holding'] else 'not held'}, gripper {g['measured_m'] * 1000:.1f} mm"
    return s


def subtitles(run, t, clock, voice):
    """The latest line spoken by the person or the robot, shown for at least 3 s of video."""
    lines = [(e["t"], "person", e["text"]) for e in run.find("person") if e.get("text")]
    if voice:
        lines += [(e["t"], "robot", e["text"]) for e in run.find("speak")]
    else:
        lines += [(e["t"], "robot", e["text"]) for e in run.events if e["kind"] in ("say", "model") and e.get("text")]
    lines.sort()
    now = [l for l in lines if l[0] <= t]
    if not now:
        return None
    last = now[-1]
    nxt = [l for l in lines if l[0] > last[0]]
    shown = clock.out_t(t) - clock.out_t(last[0])
    if shown > 3.5 and (nxt or shown > 6):
        return None
    return last


def render(run, clock, t, voice, fonts):
    w = run.wall(t)
    img = Image.new("RGB", (W, H), (16, 18, 24))
    head = Image.open(run.frame("head", w)).convert("RGB")
    img.paste(head.crop((0, 0, head.width // 2, head.height)).resize((960, 720), Image.LANCZOS), (0, 0))
    d = ImageDraw.Draw(img, "RGBA")
    for i, cam in enumerate(("left_wrist", "right_wrist")):
        y = i * 240
        img.paste(Image.open(run.frame(cam, w)).convert("RGB").resize((320, 240), Image.LANCZOS), (960, y))
        d.rectangle((960, y, 1280, y + 22), fill=(0, 0, 0, 150))
        d.text((968, y + 1), cam.replace("_", " ") + " camera", font=fonts["s"], fill=(230, 230, 230))
    d.line((960, 0, 960, 720), fill=(16, 18, 24), width=2)
    d.line((960, 240, 1280, 240), fill=(16, 18, 24), width=2)

    # event panel
    d.rectangle((960, 480, 1280, 720), fill=(16, 18, 24))
    d.text((968, 484), "run log (t = wall clock)", font=fonts["s"], fill=(140, 200, 190))
    rows = [(e["t"], describe(run, e, voice)) for e in run.events if e["t"] <= t]
    rows = [r for r in rows if r[1]][-8:]
    for j, (et, text) in enumerate(rows):
        hot = "HOLD" in text
        d.text((966, 510 + j * 26), f"{et:5.2f}", font=fonts["monos"], fill=(150, 150, 150))
        d.text((1018, 508 + j * 26), clip(text, 36), font=fonts["xs"], fill=(255, 196, 0) if hot else (225, 225, 225))

    # banner: what this is and how fast it plays
    rt = clock.realtime(t)
    speed = "played at wall clock (1×)" if rt else f"played at robot time (≈{1 / run.rtf:.1f}× wall clock)"
    d.rectangle((0, 0, 960, 34), fill=(0, 0, 0, 160))
    d.text((12, 4), f"Simulation (Isaac Sim, Unitree G1-D) · {speed}", font=fonts["m"],
           fill=(255, 196, 0) if rt else (235, 235, 235))
    d.text((12, 40), f"wall {max(t, 0):6.2f} s   robot {run.sim(w) - run.sim(run.wall(0)):6.2f} s   backend: {run.backend}",
           font=fonts["mono"], fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))

    s = status_line(run, t, voice)
    if s:
        hold = s.startswith("HOLD")
        tw = d.textlength(s, font=fonts["m"])
        d.rectangle((948 - tw - 16, 40, 948, 74), fill=(200, 40, 40, 220) if hold else (13, 116, 108, 220))
        d.text((948 - tw - 8, 43), s, font=fonts["m"], fill=(255, 255, 255))

    sub = subtitles(run, t, clock, voice)
    if sub:
        _, who, text = sub
        main = f"{'Person' if who == 'person' else 'Robot'}: {text}"
        while d.textlength(main, font=fonts["l"]) > 900:
            main = main[:-2] + "…"
        gloss = GLOSS.get(text) if who == "person" else None
        y = 720 - (96 if gloss else 62)
        tw = max(d.textlength(main, font=fonts["l"]), d.textlength(gloss or "", font=fonts["m"]))
        d.rectangle((480 - tw / 2 - 16, y - 6, 480 + tw / 2 + 16, 714), fill=(0, 0, 0, 170))
        d.text((480 - d.textlength(main, font=fonts["l"]) / 2, y), main, font=fonts["l"],
               fill=(255, 255, 255) if who == "person" else (160, 230, 220))
        if gloss:
            d.text((480 - d.textlength(gloss, font=fonts["m"]) / 2, y + 44), gloss, font=fonts["m"], fill=(210, 210, 210))
    return img


def audio_track(run, clock, path):
    total = np.zeros(int((clock.length + 1) * AUDIO_RATE), dtype=np.float32)
    for t, seconds, wav in sounds(run):
        pcm = subprocess.run(["ffmpeg", "-v", "error", "-i", str(wav), "-ac", "1", "-ar", str(AUDIO_RATE), "-f", "f32le", "-"],
                             capture_output=True, check=True).stdout
        x = np.frombuffer(pcm, dtype=np.float32)[: int(seconds * AUDIO_RATE)]
        at = int(clock.out_t(t) * AUDIO_RATE)
        total[at: at + len(x)] += x[: len(total) - at]
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "f32le", "-ar", str(AUDIO_RATE), "-ac", "1", "-i", "-", str(path)],
                   input=np.clip(total, -1, 1).tobytes(), check=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec", type=Path)
    ap.add_argument("log", type=Path)
    ap.add_argument("--name", required=True)
    ap.add_argument("--out", type=Path, default=Path("media"))
    ap.add_argument("--root", type=Path, default=Path("."), help="where efferent ran (wav paths in the log are relative to it)")
    ap.add_argument("--voice", action="store_true", help="speech run: subtitles from the mouth, audio track")
    ap.add_argument("--crf", type=int, default=24)
    ap.add_argument("--gif-mb", type=float, default=6.0, help="the GIF is made smaller until it fits")
    ap.add_argument("--poster-at", default="done", help="'done' (last job finished), 'hold', or a log time")
    a = ap.parse_args()

    run = Run(a.rec, a.log, a.root)
    clock = Clock(run, -1.0, run.t_end + 2.0, realtime_windows(run, a.voice))
    fonts = {"xs": font(13), "s": font(15), "m": font(20), "l": font(30, True),
             "mono": ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 17),
             "monos": ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 13)}
    a.out.mkdir(parents=True, exist_ok=True)
    mp4 = a.out / f"{a.name}.mp4"

    cmd = ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-"]
    wav = a.rec / "audio.wav"
    if a.voice:
        audio_track(run, clock, wav)
        cmd += ["-i", str(wav), "-c:a", "aac", "-b:a", "96k", "-shortest"]
    cmd += ["-c:v", "libx264", "-preset", "slow", "-crf", str(a.crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(mp4)]
    enc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    n = int(clock.length * FPS)
    for i in range(n):
        enc.stdin.write(render(run, clock, clock.log_t(i / FPS), a.voice, fonts).tobytes())
    enc.stdin.close()
    if enc.wait():
        raise SystemExit("ffmpeg failed")

    gif = a.out / f"{a.name}.gif"
    for width, fps in ((720, 8), (640, 8), (640, 6), (560, 6), (480, 6), (480, 5)):
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(mp4), "-vf",
                        f"fps={fps},scale={width}:-1:flags=lanczos,split[x][y];[x]palettegen=max_colors=128:stats_mode=diff[p];"
                        "[y][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle", str(gif)], check=True)
        if gif.stat().st_size <= a.gif_mb * 1e6:
            print(f"gif {width} px, {fps} fps")
            break

    if a.poster_at == "done":
        at = max(e["t"] for e in run.find("job") if ((e["outcome"].get("result") or {}).get("gripper") or {}).get("holding")) + 0.3
    elif a.poster_at == "hold":
        at = run.find("hold")[0]["t"] + 0.05
    else:
        at = float(a.poster_at)
    render(run, clock, at, a.voice, fonts).save(a.out / f"poster-{a.name}.jpg", quality=88)

    for p in (mp4, gif, a.out / f"poster-{a.name}.jpg"):
        print(f"{p}  {p.stat().st_size / 1e6:.2f} MB")
    print(f"video {clock.length:.1f} s for {run.t_end:.1f} s of wall clock; robot time ran at {run.rtf:.3f}× wall clock; "
          f"log offset {run.off:.3f}")


if __name__ == "__main__":
    main()
