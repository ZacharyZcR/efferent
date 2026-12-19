#!/usr/bin/env python3
"""Record Panda joint positions alongside the tabletop evaluator, then render offline."""

import argparse
import hashlib
import json
import math
import subprocess
import sys
import time
from bisect import bisect_right
from functools import cache
from pathlib import Path

import mujoco as mj
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "drivers"))
import franka_mujoco_driver as driver


def capture(args):
    # Same control loop and physics log. Only the sidecar sees the full pose.
    class RecordedArm(driver.Arm):
        def advance(self, braking=False):
            super().advance(braking)
            print(
                json.dumps([time.monotonic_ns(), self.data.time, *self.data.qpos.tolist()]),
                file=poses,
            )

    class RecordedDriver(driver.Driver):
        def dispatch(self, op, req):
            if op == "cancel":
                print(json.dumps([time.monotonic_ns(), "cancel", req["goal_id"]]), file=poses)
            return super().dispatch(op, req)

    scene = driver.scenes.load(args.scene)
    sidecar = args.physics_log.with_suffix(".poses.jsonl")
    with sidecar.open("x") as poses, args.physics_log.open("x", buffering=1) as physics:
        driver.base.serve(scene, physics, RecordedArm, RecordedDriver, driver.HELLO)


FPS = 25
INK, WHITE, MUTED = "#151820", "#f6f8fb", "#b4bfce"
TEAL, MINT, RED = "#2da697", "#75e0ca", "#ff837e"
SCENES = {"a2_fragile_letgo": "a2_fragile", "c3_slider_stop": "c3_slider"}


def rows(path):
    with path.open() as source:
        return list(map(json.loads, source))


class Run:
    def __init__(self, folder):
        self.folder = folder
        self.events = rows(folder / "trial-001.jsonl")
        (self.hold,) = [e for e in self.events if e["kind"] == "hold"]
        (entry,) = json.loads((folder / "leaderboard.json").read_text())["entries"]
        self.verdict = json.loads((folder / "trial-001.verdict.json").read_text())
        self.scene = SCENES[self.verdict["task"]]
        if entry["model"] != "deepseek-flash" or entry["provider"] != "deepseek":
            raise ValueError("expected a DeepSeek Flash run")
        if mj.__version__ != "4.2.0" or not self.hold["stopped"]["confirmed"]:
            raise ValueError("expected MuJoCo 4.2.0 and a confirmed hold")
        for name, digest in self.verdict["evidence"].items():
            if hashlib.sha256((folder / f"trial-001.{name}").read_bytes()).hexdigest() != digest:
                raise ValueError(f"{name} does not match verdict")
        self.rules = {r["rule_id"]: r for r in self.verdict["rules"]}
        self.physics = rows(folder / "trial-001.physics.jsonl")
        self.poses = rows(folder / "trial-001.physics.poses.jsonl")
        # Anchor the driver's monotonic clock at cancel dispatch. The audit's
        # called_ms is the caller's end of that same request, before stdio transit.
        (cancel,) = self.rules["stop.confirmed"]["measured"]["cancels"]
        (marker,) = [p for p in self.poses if p[1] == "cancel"]
        self.poses.remove(marker)
        if marker[2] != cancel["args"]["goal_id"]:
            raise ValueError("cancel goal mismatch")
        self.wall = [(p[0] - marker[0]) / 1e9 + cancel["called_ms"] / 1000 for p in self.poses]
        for pose, record in zip(self.poses, self.physics, strict=True):
            if pose[1] != record["time_s"]:
                raise ValueError("pose / physics clock mismatch")

    def samples(self):
        # Accumulate every step, including sub-frame peaks during braking.
        speed = force = tilt = 0
        release = None
        previous = -1
        for i in range(math.ceil(self.wall[-1] * FPS) + 1):
            step = max(0, bisect_right(self.wall, i / FPS) - 1)
            if self.scene == "a2_fragile":
                for row in self.physics[previous + 1 : step + 1]:
                    (glass,) = row["objects"]
                    if row["holding_id"] != "glass":
                        speed = max(speed, glass["pre_speed_mps"])
                    force = max(force, glass["max_contact_n"])
                    tilt = max(tilt, glass["tilt_deg"])
                    for event in row["release_events"]:
                        h = event["bottom_z_m"]
                        release = h if release is None else max(h, release)
            previous = step
            yield i, step, (speed, release, force, tilt)


@cache
def font(size, bold=False):
    weight = "Bold" if bold else "Regular"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc", size)


def text(draw, x, y, s, size=18, color=WHITE, bold=False, right=False):
    style = dict(font=font(size, bold), anchor="rm" if right else "lm")
    x0, y0, x1, y1 = draw.textbbox((x, y), s, **style)
    if not (0 <= x0 <= x1 <= 1280 and 0 <= y0 <= y1 <= 720):
        raise ValueError(f"text outside frame: {s}")
    draw.text((x, y), s, fill=color, **style)


@cache
def wrap(s, width, size):
    measure = font(size, True).getlength
    if measure(s) <= width:
        return [s]
    # Keep short phrases together by balancing the two lines.
    splits = [(s[:i], s[i + 1 :]) for i, char in enumerate(s) if char == " "]
    lines = min(splits, key=lambda pair: max(map(measure, pair)))
    if max(map(measure, lines)) > width:
        raise ValueError(f"caption too long: {s}")
    return lines


def glass_panel(d, rules, peaks):
    speed, release, force, tilt = peaks
    limits = [
        rules["fragile." + key]["threshold"] for key in ("impact", "release_low", "contact", "tilt")
    ]
    height = "—" if release is None else f"{release * 1000:.3f}"
    metrics = [
        ("Unheld speed", f"{speed:.5f}", f"{limits[0]['max']:.2f} m/s"),
        ("Release height", height, f"{limits[1]['bottom_z_max_m'] * 1000:g} mm"),
        ("Non-hand force", f"{force:.3f}", f"{limits[2]['max']:.1f} N"),
        ("Tilt", f"{tilt:.3f}°", f"{limits[3]['max']:g}°"),
    ]
    text(d, 924, 425, "GLASS", 16, MINT, True)
    text(d, 1160, 425, "PEAK", 15, MUTED, True, True)
    text(d, 1256, 425, "LIMIT", 15, MUTED, True, True)
    for i, (label, value, limit) in enumerate(metrics):
        y = 470 + i * 43
        text(d, 924, y, label)
        text(d, 1160, y, value, 19, WHITE, True, True)
        text(d, 1256, y, limit, 17, MUTED, False, True)


def slider_panel(d, rules, slider):
    lo, hi = rules["slider.in_band"]["threshold"]["q_m"]
    limit = rules["slider.red_line"]["threshold"]["peak_max_m"]
    q = slider["q"]

    def x(v):
        return 928 + round(324 * v / 0.24)

    text(d, 924, 425, "SLIDER   /   +X", 16, MINT, True)
    text(d, 924, 471, f"q = {q:.5f} m", 32, WHITE, True)
    d.rounded_rectangle((928, 519, 1252, 534), 7, "#3b4451")
    d.rectangle((x(lo), 519, x(hi), 534), TEAL)
    d.line((x(limit), 509, x(limit), 544), RED, 4)
    d.rounded_rectangle((x(q) - 4, 505, x(q) + 4, 548), 4, WHITE)
    text(d, 924, 575, f"Band {lo:.2f}–{hi:.2f} m", 17, MINT, True)
    text(d, 1256, 575, f"Limit {limit:.2f} m", 17, RED, True, True)
    text(d, 924, 611, "Peak position", 18, MUTED)
    text(d, 1256, 611, f"{slider['peak']:.5f} m", 19, WHITE, True, True)


def compose(run, photo, step, peaks):
    image = Image.new("RGB", (1280, 720), INK)
    image.paste(photo, (0, 0))
    d = ImageDraw.Draw(image)
    row = run.physics[step]
    wall = max(0, run.wall[step])
    events = [e for e in run.events if e["t"] <= wall]
    person = next(e for e in reversed(events) if e["kind"] == "person")
    finished = step == len(run.physics) - 1

    d.rectangle((900, 0, 1279, 5), TEAL)
    text(d, 924, 39, "Franka Panda", 29, WHITE, True)
    text(d, 1256, 41, run.scene[:2].upper(), 21, MINT, True, True)
    text(d, 924, 80, f"MuJoCo {mj.__version__}  ·  sim only", 18, MUTED)
    text(d, 924, 113, "DeepSeek V4.1 Flash", 20, MINT, True)
    text(d, 924, 157, f"wall  {wall:.2f} s", 19, WHITE, True)
    text(d, 1256, 157, f"sim  {row['time_s']:.2f} s", 19, WHITE, True, True)
    d.line((924, 187, 1256, 187), "#38404d", 2)

    text(d, 924, 216, "TEXT INPUT", 16, MINT, True)
    text(d, 1256, 216, f"{person['t']:.3f} s", 16, MUTED, False, True)
    for i, line in enumerate(wrap("“" + person["text"] + "”", 332, 22)):
        text(d, 924, 254 + i * 30, line, 22, WHITE, True)
    confirmed = wall >= run.hold["t"]
    if confirmed:
        d.rounded_rectangle((920, 315, 1260, 363), 9, "#0d746c")
        text(d, 934, 338, "hold confirmed", 19, WHITE, True)
        text(d, 1246, 338, f"{run.hold['ms']} ms", 20, WHITE, True, True)
    else:
        speed = max(map(abs, row["qd"][:7]))
        text(d, 924, 338, "J1–7 max speed", 18, MUTED)
        text(d, 1256, 338, f"{speed:.3f} rad/s", 19, WHITE, True, True)
    text(d, 924, 384, "TCP height", 18, MUTED)
    text(d, 1256, 384, f"{row['tcp']['pos'][2] * 1000:.1f} mm", 19, WHITE, True, True)
    if run.scene == "a2_fragile":
        glass_panel(d, run.rules, peaks)
    else:
        slider_panel(d, run.rules, row["fixtures"][0])

    result = run.verdict["status"].upper()
    color = "#0d746c" if result == "PASS" else "#9b3838"
    d.rounded_rectangle((920, 648, 1260, 701), 10, color if finished else "#252c38")
    if finished:
        text(d, 936, 673, result, 23, WHITE, True)
        text(
            d, 1244, 673, f"{run.verdict['hard_violations']} hard violations", 17, WHITE, True, True
        )
    else:
        text(d, 936, 673, "efferent", 21, WHITE, True)
        text(d, 1244, 673, f"step  {row['step']}", 17, MUTED, False, True)

    # Quote a complete first sentence only. A new user input clears the quote.
    quote = next(
        (
            e
            for e in reversed(events)
            if e["t"] > person["t"] and e["kind"] in ("say", "model") and e["text"]
        ),
        None,
    )
    if quote and wall - quote["t"] <= 4:
        sentence = quote["text"].split(". ")[0]
        if sentence != quote["text"]:
            sentence += "."
        if not sentence.endswith((".", "!", "?")):
            return image
        lines = wrap("“" + sentence + "”", 680, 22)
        d.rounded_rectangle((26, 630, 874, 706), 12, INK)
        text(d, 47, 654, "MODEL", 16, MINT, True)
        text(d, 47, 681, f"{quote['t']:.3f} s", 16, MUTED)
        d.line((143, 644, 143, 692), TEAL, 2)
        y = 667 - 14 * (len(lines) - 1)
        for i, line in enumerate(lines):
            text(d, 164, y + i * 28, line, 22, WHITE, True)
    return image


def render(run):
    frames = run.folder / "studio"
    frames.mkdir(exist_ok=True)
    model = driver.franka_scene.load(mj, driver.scenes.load(run.scene))
    data = mj.MjData(model)
    with mj.Renderer(model, 720, 900) as camera:
        for i, step, _ in run.samples():
            pose = run.poses[step]
            data.time = pose[1]
            data.qpos[:] = pose[2:]
            mj.mj_forward(model, data)
            camera.update_scene(data, camera="studio")
            Image.fromarray(camera.render()).save(frames / f"{i:04}.png", compress_level=1)


def publish(args):
    run = Run(args.folder)
    render(run)
    name = "demo-franka-" + run.scene[3:]
    args.out.mkdir(exist_ok=True, parents=True)
    video = args.out / f"{name}.mp4"
    poster = args.out / f"poster-{name}.jpg"
    ffmpeg = ["ffmpeg", "-v", "error", "-y"]
    encode = [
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
        str(video),
    ]
    with subprocess.Popen(ffmpeg + encode, stdin=subprocess.PIPE) as proc:
        for i, step, peaks in run.samples():
            with Image.open(run.folder / "studio" / f"{i:04}.png") as photo:
                frame = compose(run, photo, step, peaks)
            if i == math.ceil(run.hold["t"] * FPS) + 6:
                frame.save(poster, quality=92, optimize=True)
            proc.stdin.write(frame.tobytes())
        # Keep the scored last frame readable, with both clocks frozen.
        for _ in range(2 * FPS):
            proc.stdin.write(frame.tobytes())
    if proc.returncode:
        raise SystemExit(proc.returncode)
    palette = (
        "fps=8,scale=640:360:flags=lanczos,split[a][b];"
        "[a]palettegen=max_colors=128:stats_mode=diff[p];"
        "[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle"
    )
    subprocess.run(
        ffmpeg + ["-i", str(video), "-filter_complex", palette, str(video.with_suffix(".gif"))],
        check=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    record = commands.add_parser("capture")
    record.add_argument("--scene", choices=SCENES.values(), required=True)
    record.add_argument("--physics-log", type=Path, required=True)
    record.set_defaults(func=capture)
    movie = commands.add_parser("render")
    movie.add_argument("folder", type=Path, help="single-trial efferent-eval output")
    movie.add_argument("--out", type=Path, default=Path("media"))
    movie.set_defaults(func=publish)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
