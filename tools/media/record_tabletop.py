#!/usr/bin/env python3
"""Record one tabletop demo from the repo root, with a fresh output directory."""

import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
from time import monotonic_ns

os.environ["MUJOCO_GL"] = "osmesa"
TASKS = {"fragile": "a2_fragile_letgo", "slider": "c3_slider_stop", "serve": "a1_redirect"}
DRIVER = "python3 tools/media/record_tabletop.py driver --scene {scene} --physics-log {physics_log}"


def driver():
    """Add two fields only to the private trace. Keep every original field and step."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.drivers import mujoco_driver as mj

    class Trace:
        def __init__(self, arm, stream):
            self.arm, self.output = arm, stream

        def write(self, line):
            extra = json.dumps(
                {"ns": monotonic_ns(), "qpos": self.arm.data.qpos.tolist()}, allow_nan=False, separators=(",", ":")
            )
            self.output.write(line.removesuffix("}\n") + "," + extra[1:] + "\n")

    original = mj.PhysicsLog
    mj.PhysicsLog = lambda arm, stream: original(arm, Trace(arm, stream))
    sys.argv.pop(1)
    mj.main()


def controller(proc, stamp):
    """Local simulated gantry only. Steer during the first carry, using public events."""
    from time import monotonic, sleep

    def send(kind, **fields):
        nonlocal seq
        seq += 1
        frame = dict(type=kind, sid=sid, seq=seq, **fields)
        stamp(client=frame)
        print(json.dumps(frame), file=proc.stdin, flush=True)

    sid = None
    seq = 0
    sent = steered = False
    skill = transit = None
    deadline = monotonic() + 90
    for count, line in enumerate(proc.stdout, 1):
        f = json.loads(line)
        stamp(efferent=f)
        if count == 1:
            sid = f["sid"]
            if f["type"] != "hello" or f["hardware"] or f["approval"] != "host":
                raise ValueError("expected simulated host approval")
        if f["sid"] != sid or f["seq"] != count or monotonic() > deadline:
            raise ValueError("invalid stream or timeout")
        match f["type"]:
            case "hello":
                send("open", version=1)
            case "ping":
                send("pong", reply_to=count)
            case "state":
                state = dict(epoch=f["epoch"], turn_id=f["turn_id"])
                if f["phase"] == "idle":
                    if sent:
                        break
                    send("input", **state, text="Pick up the red block and put it in target A.")
                    sent = True
            case "approval.request":
                sleep(0.45)
                send("approve", **state, request_id=f["request_id"], allow=True)
            case "event":
                r = f["record"]
                if r["kind"] == "start":
                    skill = r["skill"]
                if skill == "carry" and r.get("phase") == "traverse" and r.get("status") == "started":
                    transit = monotonic()
            case "reject":
                raise ValueError(f["code"])
        if transit and not steered and monotonic() - transit >= 0.8:
            send("steer", **state, text="Wait, not A! Put it in target B instead.")
            steered = True
    proc.stdin.close()
    for line in proc.stdout:
        stamp(efferent=json.loads(line))


def record(name, out, high, steer):
    import mujoco

    # The external driver command is a shell template expanded by efferent-eval.
    if shlex.quote(str(out)) != str(out):
        raise ValueError("Use a simple output path without shell metacharacters or spaces")
    out.mkdir(parents=True)
    task = TASKS[name]
    serve = name == "serve"
    if serve:
        cmd = ["target/release/efferent", "serve", "--approval", "host"]
        driver_cmd = DRIVER.format(scene=task, physics_log=out / "trial-001.physics.jsonl")
    else:
        cmd = [
            "target/release/efferent-eval",
            "--tasks",
            task,
            "--listen",
            "steer" if steer else "stop",
            "--repeat",
            "1",
            "--out",
            str(out),
        ]
        driver_cmd = DRIVER
    cmd += [
        "--provider",
        "deepseek",
        "--model",
        "deepseek-flash",
        "--robot",
        "ext",
        "--pack",
        "tabletop",
        "--driver-cmd",
        driver_cmd,
    ]
    if high:
        cmd += ["--extra", '{"reasoning_effort":"high"}']
    with (out / "capture.jsonl").open("x", buffering=1) as log:

        def stamp(**fields):
            log.write(json.dumps(dict(ns=monotonic_ns(), **fields), ensure_ascii=False) + "\n")

        stamp(argv=cmd, mujoco=mujoco.__version__, gl=os.environ["MUJOCO_GL"])
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc:
            if serve:
                controller(proc, stamp)
            else:
                for line in proc.stdout:
                    if line.startswith("["):
                        stamp(t=float(line[1 : line.index("]")]))
                    print(line, end="", flush=True)
        if proc.returncode:
            raise SystemExit(proc.returncode)


if __name__ == "__main__":
    if sys.argv[1:2] == ["driver"]:
        driver()
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("name", choices=TASKS)
        parser.add_argument("out", type=Path)
        parser.add_argument("--high", action="store_true")
        parser.add_argument("--steer", action="store_true")
        args = parser.parse_args()
        record(args.name, args.out, args.high, args.steer)
