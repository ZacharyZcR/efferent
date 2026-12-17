#!/usr/bin/env python3
"""Record a real efferent run from the side: poll the launcher's cameras and
simulation clock while efferent runs, and stamp every line efferent prints
with the time it arrived, so compose.py can line the run log up with the frames.

    tools/media/record.py --launcher http://127.0.0.1:18092 --out /tmp/rec \
        -- ./target/release/efferent run --launcher http://127.0.0.1:18092 \
           --script examples/demo.json --no-approval

Times are time.monotonic(), like efferent's own log clock: the system clock
can step during a run (WSL's did, by a second). Only reads from the launcher
(GET /api/camera, sim_control status); efferent is the only thing that drives
the robot. Standard library only.
"""

import argparse
import json
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

CAMERAS = ("head", "left_wrist", "right_wrist")


def get(url, body=None, timeout=3.0):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, headers={"content-type": "application/json"})
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(req, timeout=timeout) as r:
        return r.read()


def poll_camera(base, cam, out, index, lock, stop):
    d = out / "frames" / cam
    d.mkdir(parents=True, exist_ok=True)
    i = 0
    while not stop.is_set():
        t0 = time.monotonic()
        try:
            jpg = get(f"{base}/api/camera?camera={cam}")
        except Exception:
            time.sleep(0.2)
            continue
        t1 = time.monotonic()
        (d / f"{i:05d}.jpg").write_bytes(jpg)
        with lock:
            index.write(json.dumps({"cam": cam, "i": i, "t0": t0, "t1": t1}) + "\n")
        i += 1


def poll_sim(base, out, stop):
    with open(out / "sim.jsonl", "w") as f:
        while not stop.is_set():
            t0 = time.monotonic()
            try:
                r = json.loads(get(f"{base}/api/agent/call",
                                   {"name": "sim_control", "arguments": {"action": "status"}}))
                f.write(json.dumps({"w": (t0 + time.monotonic()) / 2, "sim_time": r["data"]["sim_time"]}) + "\n")
                f.flush()
            except Exception:
                pass
            time.sleep(0.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--launcher", required=True)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--pre", type=float, default=2.0, help="seconds recorded before efferent starts")
    ap.add_argument("--post", type=float, default=4.0, help="seconds recorded after it exits")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd[:1] == ["--"] else a.cmd
    a.out.mkdir(parents=True, exist_ok=True)

    stop, lock = threading.Event(), threading.Lock()
    index = open(a.out / "frames.jsonl", "w")
    threads = [threading.Thread(target=poll_camera, args=(a.launcher, c, a.out, index, lock, stop))
               for c in CAMERAS]
    threads.append(threading.Thread(target=poll_sim, args=(a.launcher, a.out, stop)))
    for t in threads:
        t.start()
    time.sleep(a.pre)

    started = time.monotonic()
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, bufsize=1)
    with open(a.out / "stdout.jsonl", "w") as f:
        f.write(json.dumps({"w": started, "unix": time.time(), "spawn": cmd}) + "\n")
        for line in proc.stdout:
            f.write(json.dumps({"w": time.monotonic(), "line": line.rstrip("\n")}) + "\n")
            f.flush()
            sys.stdout.write(line)
    code = proc.wait()
    time.sleep(a.post)
    stop.set()
    for t in threads:
        t.join()
    index.close()
    print(f"efferent exited {code}; recording in {a.out}", file=sys.stderr)
    sys.exit(code)


if __name__ == "__main__":
    main()
