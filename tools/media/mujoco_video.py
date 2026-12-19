#!/usr/bin/env python3
"""Replay the archived tabletop runs at wall speed, from the repository root."""

import argparse
from bisect import bisect_right
from functools import cache
import hashlib
import json
import lzma
import os
from pathlib import Path
from statistics import median
import subprocess
import sys

os.environ["MUJOCO_GL"] = "osmesa"
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from tools.drivers.mujoco_driver import Arm, scenes
from tools.media.compose import FPS, font, jsonl

BG, CARD, LINE = "#151820", "#1f2530", "#343d48"
WHITE, MUTED = "#f4f7fa", "#acbac9"
TEAL, JADE, MINT, GOLD, RED = "#0d746c", "#2da697", "#61e1c6", "#ffca72", "#ff7474"
SCENES = {"fragile": "a2_fragile", "slider": "c3_slider", "serve": "a1_redirect"}
# distance, look-at, azimuth, elevation. The second camera cuts in on a logged phase.
WIDE = 1.20, (0.36, 0, 0.12), 105, -28
DETAIL = {
    "fragile": (0.55, (0.285, 0, 0.09), 105, -20),
    "slider": (0.49, (0.32, 0.115, 0.075), 108, -26),
    "serve": (0.85, (0.37, 0, 0.10), 115, -36),
}


def peaks(rows):
    speed = force = tilt = 0
    height = None
    for step in rows:
        (obj,) = step["objects"]
        if step["holding_id"] != obj["id"]:
            speed = max(speed, obj["pre_speed_mps"])
        for release in step["release_events"]:
            z = release["bottom_z_m"]
            height = z if height is None else max(height, z)
        force = max(force, obj["max_contact_n"])
        tilt = max(tilt, obj["tilt_deg"])
        step["peaks"] = speed, height, force, tilt


class Run:
    def __init__(self, name, root):
        self.name = name
        path = root / f"demo-{name}"
        meta, *capture = jsonl(path.with_suffix(".capture.jsonl"))
        args = meta["argv"]
        assert args[args.index("--model") + 1] == "deepseek-flash" and "--scripted" not in args
        assert args[args.index("--provider") + 1] == "deepseek"
        assert meta["mujoco"] == mj.__version__ == "4.2.0" and meta["gl"] == "osmesa"
        session = jsonl(path.with_suffix(".jsonl"))
        raw = lzma.decompress(path.with_suffix(".physics.jsonl.xz").read_bytes())
        self.steps = list(map(json.loads, raw.splitlines()))
        self.scene = scenes.load(SCENES[name], False)
        self.wire = []
        if name == "serve":
            assert session[0]["model"] == "deepseek-flash"
            ref = capture[0]["ns"]
            for row in capture:
                self.wire.append(((row["ns"] - ref) / 1e9, "client" in row, row.get("client") or row["efferent"]))
            self.events = [dict(f["record"], t=t) for t, _, f in self.wire if f["type"] == "event"]
            steer = next(t for t, _, f in self.wire if f["type"] == "steer")

        else:
            verdict = json.loads(path.with_suffix(".verdict.json").read_text())
            assert hashlib.sha256(raw).hexdigest() == verdict["evidence"]["physics.jsonl"]
            self.rules = {r["rule_id"]: r for r in verdict["rules"]}
            self.status = verdict["status"].upper()
            if self.status != "PASS":
                raise ValueError("These layouts require a passing trial")
            self.events = session
            assert [x["t"] for x in capture] == [x["t"] for x in self.events]
            # Robust to an occasional delayed stdout line. Use log t for events.
            ref = median(x["ns"] - round(x["t"] * 1e9) for x in capture)

        self.times = [(s["ns"] - ref) / 1e9 for s in self.steps]
        assert all(s["step"] == i for i, s in enumerate(self.steps, 1))
        assert self.times == sorted(self.times)
        hold = next(e for e in self.events if e["kind"] == "hold" and e["stopped"]["confirmed"])
        self.hold = hold["t"]
        self.ms = round(1000 * (self.hold - steer)) if self.wire else hold["ms"]
        self.cut = next(e["t"] for e in self.events if e.get("phase") == "descend" and e.get("status") == "started")
        self.end = max(self.times[-1], self.events[-1]["t"])
        if name == "fragile":
            peaks(self.steps)
            self.limits = []
            self.results = []
            for key, value in zip(("impact", "release_low", "contact", "tilt"), self.steps[-1]["peaks"]):
                rule = self.rules["fragile." + key]
                metric = "highest_release_m" if key == "release_low" else "peak"
                assert abs(value - rule["measured"][metric]) < 1e-10
                self.results.append(rule["status"].upper())
                self.limits.append(next(iter(rule["threshold"].values())))
        print(name, len(self.steps), "steps, end", self.end, "hold", self.hold, self.ms, "ms", flush=True)


@cache
def face(size, style):
    if style == "mono":
        return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", size)
    return font(size, style == "bold")


class Canvas:
    def __init__(self):
        self.image = Image.new("RGB", (1280, 720), BG)
        self.d = ImageDraw.Draw(self.image)

    def label(self, x, y, s, size=18, color=WHITE, style="", end=1260):
        f = face(size, style)
        box = self.d.textbbox((x, y), s, font=f, anchor="lm")
        assert box[2] <= end and box[3] < 720 and box[1] >= 0, (s, box, end)
        self.d.text((x, y), s, font=f, fill=color, anchor="lm")

    def box(self, x, y, w, h, color=CARD, r=8):
        self.d.rounded_rectangle((x, y, x + w - 1, y + h - 1), r, fill=color)

    def header(self, run, t, step):
        for i, offset in enumerate((10, 8, 6)):
            x, y = 16 + offset, 19 + i * 10
            self.d.polygon([(x, y), (x + 28 - i * 2, y), (x + 23 - i * 2, y + 7), (x - 5, y + 7)], MINT)
        self.label(68, 31, "efferent", 26, WHITE, "bold")
        self.label(213, 33, run.scene["name"], 20, MINT, "mono")
        self.label(457, 33, "MuJoCo 4.2.0", 17, MUTED)
        self.label(614, 33, "DeepSeek V4.1 Flash", 19, WHITE, "bold", 832)
        self.label(864, 33, "wall", 16, MUTED)
        self.label(910, 33, f"{t:6.2f} s", 18, WHITE, "mono")
        self.label(1080, 33, "sim", 16, MUTED)
        self.label(1126, 33, f"{step['time_s']:6.2f} s", 18, WHITE, "mono")
        self.d.line((840, 0, 840, 720), LINE)
        self.d.line((0, 64, 1280, 64), JADE, width=2)

    def dialogue(self, run, t, events):
        if run.wire:
            lines = [
                (et, f["type"], f["text"]) for et, _, f in run.wire if et <= t and f["type"] in ("input", "steer")
            ]
            lines += [(e["t"], "answer", e["text"]) for e in events if e["kind"] == "answer"]
        else:
            lines = [(e["t"], e["kind"], e["text"]) for e in events if e["kind"] in ("person", "say")]
        if not lines:
            return
        at, who, s = lines[-1]
        hot = who in ("person", "steer") and len(lines) > 1
        color = GOLD if hot else MINT
        self.box(24, 616, 5, 82, color, 2)
        self.label(46, 628, who.upper(), 16, color, "bold")
        self.label(146, 628, f"{at:.3f} s", 15, MUTED, "mono")
        if face(26, "bold").getlength(s) <= 766:
            self.label(46, 671, s, 26, WHITE, "bold", 820)
            return
        words = s.split()
        i = min(range(1, len(words)), key=lambda i: abs(len(" ".join(words[:i])) - len(s) / 2))
        for y, part in zip((658, 689), (words[:i], words[i:])):
            self.label(46, y, " ".join(part), 23, WHITE, "", 820)

    def fragile(self, run, step, done):
        self.label(864, 98, "Glass  /  peak readings", 22, WHITE, "bold")
        if done:
            self.box(1178, 81, 78, 36, TEAL)
            self.label(1194, 98, run.status, 18, WHITE, "bold")
        labels = ["Unheld speed", "Release height", "Contact force", "Tilt"]
        units = ["m/s", "mm", "N", "°"]
        for i, (key, value, limit, unit) in enumerate(zip(labels, step["peaks"], run.limits, units)):
            y = 149 + i * 52
            self.label(864, y, key, 17, MUTED, end=1004)
            factor = 1000 if i == 1 else 1
            actual = "—" if value is None else f"{value * factor:.{[5, 3, 3, 4][i]}f}"
            cap = f"{limit * factor:.{[2, 0, 1, 0][i]}f}"
            self.label(1007, y, actual, 18, MINT, "mono", 1100)
            self.label(1101, y, f"/ {cap} {unit}", 17, WHITE, end=1204)
            if done:
                self.box(1204, y - 13, 52, 28, TEAL, 5)
                self.label(1210, y, run.results[i], 15, WHITE, "bold")
            self.d.line((864, y + 25, 1256, y + 25), LINE)

    def slider(self, run, step, done):
        q, peak = (step["fixtures"][0][k] for k in ("q", "peak"))
        lo, hi = run.rules["slider.in_band"]["threshold"]["q_m"]
        red = run.rules["slider.red_line"]["threshold"]["peak_max_m"]
        span = run.scene["fixtures"][0]["range"][1]

        def x(v):
            return 878 + round(360 * v / span)

        self.label(864, 98, "Slider  /  +x", 22, WHITE, "bold")
        if done:
            self.box(1178, 81, 78, 36, TEAL)
            self.label(1194, 98, run.status, 18, WHITE, "bold")
        for at, key, v in [(864, "q", q), (1072, "peak", peak)]:
            self.label(at, 145, key, 17, MUTED, "mono")
            self.label(at, 181, f"{v:.5f} m", 26, MINT if key == "q" else WHITE, "mono")
        self.box(x(0), 228, 360, 20, LINE, 4)
        self.box(x(lo), 228, x(hi) - x(lo), 20, TEAL, 0)
        self.box(x(red) - 2, 219, 4, 38, RED, 1)
        self.d.line((x(0), 238, x(q), 238), MINT, width=4)
        self.d.ellipse((x(q) - 7, 231, x(q) + 7, 245), fill=WHITE)
        self.label(870, 269, "0", 15, MUTED, "mono")
        self.label(1207, 269, f"{span:.2f}", 15, MUTED, "mono")
        self.label(864, 310, f"Band  {lo:.2f}–{hi:.2f} m", 17, MINT, "bold", 1065)
        self.label(1080, 310, f"Limit  {red:.2f} m", 17, RED, "bold")
        self.d.line((864, 330, 1256, 330), LINE)

    def log(self, events):
        self.label(864, 364, "Session log", 20, WHITE, "bold")
        rows = []
        for e in events:
            k = e["kind"]
            if k == "start":
                text = f"job {e['job']}   {e['skill']}"
            elif k == "progress" and e["status"] == "started":
                text = f"job {e['job']}   {e['phase']}"
            elif k in ("stale", "job"):
                text = f"job {e['job']}   {e['outcome']['outcome']}"
            elif k == "model":
                text = f"model   {e['s']:.2f} s"
            elif k == "hold":
                text = f"hold confirmed   {e['ms']} ms"
            elif k in ("person", "say", "end"):
                text = k
            else:
                continue
            rows.append((e["t"], text, GOLD if k == "hold" else MINT if k == "person" else WHITE))
        self.rows(rows[-7:], 406)

    def rows(self, rows, y):
        for i, (at, text, color) in enumerate(rows):
            yy = y + 34 * i
            if i == len(rows) - 1:
                self.box(856, yy - 15, 408, 33, CARD, 5)
            self.label(865, yy, f"{at:6.3f}", 17, MUTED, "mono", 940)
            self.label(950, yy, text, 18, color)

    def protocol(self, run, t):
        state = request = approved = None
        rows = []
        for at, client, f in run.wire:
            if at > t:
                break
            k = f["type"]
            text = k
            color = MINT if client else WHITE
            if k == "state":
                state = f
                continue
            if k == "approval.request":
                request, approved = f, None
                color = GOLD
            elif k == "approve":
                assert request["request_id"] == f["request_id"]
                approved = json.dumps(f["allow"])
                text += f"   allow: {approved}"
            elif k == "event":
                e = f["record"]
                if e["kind"] == "progress" and e["status"] == "started":
                    text += f"   {e['phase']}"
                elif e["kind"] == "hold" and e["stopped"]["confirmed"]:
                    text += "   hold confirmed"
                    color = GOLD
                elif e["kind"] in ("turn_end", "approval_end"):
                    text += f"   {e['status']}"
                elif e["kind"] == "start":
                    text += f"   {e['skill']}"
                elif e["kind"] == "tool" and e["out"].startswith("not started"):
                    text += "   not started"
                else:
                    continue
            elif k in ("ping", "pong", "ack"):
                continue
            arrow = "→" if client else "←"
            rows.append((at, f"{arrow}  {f['seq']}   {text}", color))
        self.label(864, 98, "serve  /  NDJSON", 22, WHITE, "bold")
        self.label(1120, 98, "approval: host", 17, MINT)
        if state:
            for x, key in [(864, "epoch"), (975, "turn_id"), (1095, "phase")]:
                self.label(x, 146, key, 16, MUTED, "mono")
                value = state[key] if key == "phase" else json.dumps(state[key])
                self.label(x, 177, value, 21, WHITE, "mono")
        self.box(859, 212, 402, 89)
        if request:
            skill = request["what"].split()[0]
            self.label(872, 235, f"request_id   /   {skill}", 17, GOLD, "bold", 1100)
            if approved:
                self.label(1132, 235, f"allow: {approved}", 17, MINT, "bold")
            self.label(872, 274, request["request_id"], 19, WHITE, "mono")
        else:
            self.label(872, 254, "hello   /   v" + str(run.wire[0][2]["version"]), 18, MUTED, "mono")
        self.label(865, 336, "→  client", 18, MINT, "bold")
        self.label(1005, 336, "←  efferent", 18, WHITE, "bold")
        self.label(1153, 336, "seq / type", 16, MUTED, "mono")
        self.rows(rows[-8:], 378)

    def targets(self, run, scene):
        # Label the two destinations beside their projected tabletop markers.
        cam = mj.mjv_averageCamera(*scene.camera)
        for zone in run.scene["zones"]:
            pos = np.array([zone["hi"][0], (zone["hi"][1] + zone["lo"][1]) / 2, 0]) - cam.pos
            scale = 265 * cam.frustum_near / (pos @ cam.forward) / cam.frustum_top
            x = round(420 + scale * (pos @ np.cross(cam.forward, cam.up))) + 12
            y = round(331 - scale * (pos @ cam.up))
            self.box(x, y - 15, 30, 30, BG, 6)
            self.label(x + 8, y - 1, zone["id"], 20, WHITE, "bold")

    def status(self, run, t, events):
        if t >= run.hold:
            self.box(860, 645, 400, 54, TEAL)
            self.label(876, 670, "hold confirmed", 21, WHITE, "bold", 1090)
            self.label(1136, 671, f"{run.ms} ms", 22, WHITE, "mono")
        else:
            self.box(860, 645, 400, 54)
            self.label(876, 670, "tabletop", 19, MUTED, "bold")
            self.label(1080, 670, "simulation", 19, MINT, "bold")
        state = ""
        for e in events:
            k = e["kind"]
            if k == "start":
                state = e["skill"]
            if k == "progress" and e["status"] == "started":
                state = e["phase"]
            if k == "hold":
                state = "hold confirmed"
            if k == "job":
                state = e["outcome"]["outcome"]
            if k == "turn_end" and e["status"] != "interrupted":
                state = e["status"]
        if state:
            self.box(20, 86, round(face(18, "bold").getlength(state)) + 32, 40, TEAL)
            self.label(36, 104, state, 18, WHITE, "bold")


def render(run, t, arm, renderer):
    done = t >= run.end
    t = min(t, run.end)
    step = run.steps[max(0, bisect_right(run.times, t) - 1)]
    arm.data.qpos[:] = step["qpos"]
    arm.data.time = step["time_s"]
    mj.mj_forward(arm.model, arm.data)
    cam = mj.MjvCamera()
    cam.distance, cam.lookat[:], cam.azimuth, cam.elevation = WIDE if t < run.cut else DETAIL[run.name]
    renderer.update_scene(arm.data, camera=cam)
    c = Canvas()
    c.image.paste(Image.fromarray(renderer.render()).resize((840, 530), Image.Resampling.LANCZOS), (0, 66))
    events = [e for e in run.events if e["t"] <= t]
    c.header(run, t, step)
    c.status(run, t, events)
    c.dialogue(run, t, events)
    if run.wire:
        c.targets(run, renderer.scene)
        c.protocol(run, t)
    else:
        if run.name == "fragile":
            c.fragile(run, step, done)
        else:
            c.slider(run, step, done)
        c.log(events)
    return c.image


def encode(run, out, preview):
    arm = Arm(mj, run.scene)
    arm.model.vis.global_.offwidth = 1680
    arm.model.vis.global_.offheight = 1060
    stem = "demo-" + run.name
    mp4 = out / (stem + ".mp4")
    poster = out / ("poster-" + stem + ".jpg")
    gif = out / (stem + ".gif")
    with mj.Renderer(arm.model, height=1060, width=1680) as renderer:
        if preview:
            for i, t in enumerate([0.48, run.hold + 0.25, run.end]):
                render(run, t, arm, renderer).save(out / f"{stem}-{i}.png")
            return
        cmd = [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1280x720",
            "-r",
            str(FPS),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-crf",
            "24",
            "-preset",
            "slow",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(mp4),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff:
            for i in range(round((run.end + 2) * FPS)):
                if (i - 1) / FPS < run.end:
                    im = render(run, i / FPS, arm, renderer)
                if i == round((run.hold + 0.25) * FPS):
                    im.save(poster, quality=93, subsampling=0)
                ff.stdin.write(im.tobytes())
        if ff.returncode or mp4.stat().st_size > 2_000_000:
            raise RuntimeError(mp4)
    for width, fps in [(800, 10), (720, 10), (720, 8), (640, 8), (640, 6)]:
        vf = (
            f"fps={fps},scale={width}:-1:flags=lanczos,split[x][y];[x]palettegen=max_colors=128:stats_mode=diff[p];"
            "[y][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle"
        )
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(mp4), "-vf", vf, str(gif)], check=True)
        if gif.stat().st_size < 2_500_000:
            print(stem, width, fps, [p.stat().st_size for p in (mp4, gif, poster)], flush=True)
            return
    raise RuntimeError(gif)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=SCENES)
    parser.add_argument("--runs", type=Path, default=Path("media/runs"))
    parser.add_argument("--out", type=Path, default=Path("media"))
    parser.add_argument("--preview", action="store_true")
    args = parser.parse_args()
    encode(Run(args.name, args.runs), args.out, args.preview)
