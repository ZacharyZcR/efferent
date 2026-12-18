#!/usr/bin/env python3
"""One simulated axis, stdio JSONL v1. Keep diagnostics on stderr."""

import json
import sys
import threading
import time

DEADMAN_MS = 500
HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "starter-python",
    "robot": "sim-axis",
    "deadman_ms": DEADMAN_MS,
    "capabilities": {
        "commands": [{"name": "move", "resumable": True}],
        "observations": ["state"],
        "probe": {
            "start": {"command": "move", "args": {"x": 0.1}},
            "hold_pos": "/pos",
        },
    },
}


class Axis:
    def __init__(self):
        self.x = 0.0
        self.active = None
        self.goals = {}
        self.last_rx = time.monotonic()
        self.tripped = False

    def stop(self, status, message):
        # Clearing active freezes this simulation. With an SDK, confirm hold
        # here before changing status. Report an error if unconfirmed.
        if self.active is not None:
            self.goals[self.active] = {"status": status, "message": message}
            self.active = None

    def tick(self, now):
        if now - self.last_rx >= DEADMAN_MS / 1000:
            self.tripped = True
            self.stop("aborted", "deadman timeout")
        if self.active is not None:
            # Replace the two-second interpolation with device feedback.
            fraction = min(1.0, (now - self.started) / 2)
            self.x = self.origin + fraction * (self.target - self.origin)
            if fraction == 1.0:
                self.stop("succeeded", "at target")

    def handle(self, req):
        now = time.monotonic()
        self.tick(now)  # A late request cannot reset an expired deadline.
        self.last_rx = now
        op = req.get("op")
        if self.tripped and op != "goal":
            return {"error": "deadman tripped: restart driver"}
        if op == "alive":
            return {"ok": True}
        if op == "observe" and req.get("what") == "state" and req.get("args") == {}:
            return {"data": {"pos": [self.x, 0, 0]}}
        if op == "start" and req.get("command") == "move":
            args = req.get("args")
            x = args.get("x") if isinstance(args, dict) else None
            if type(x) not in (int, float) or not -1 <= x <= 1 or len(args) != 1:
                return {"error": "move requires only x in [-1, 1] metres"}
            if self.active is not None:
                return {"error": "axis busy"}
            # Issue a non-blocking SDK start here, after validating the target.
            self.started, self.origin, self.target = now, self.x, x
            self.active = str(len(self.goals) + 1)
            self.goals[self.active] = {"status": "executing"}
            return {"goal_id": self.active}
        if op in ("goal", "cancel"):
            gid = req.get("goal_id")
            if not isinstance(gid, str) or gid not in self.goals:
                return {"error": "unknown goal"}
            if op == "cancel" and gid == self.active:
                self.stop("canceled", "holding")
            return self.goals[gid]
        return {"error": "unsupported request"}


def main():
    axis = Axis()
    lock = threading.Lock()

    # Keep the watchdog running even if the runtime stops reading stdout.
    def watchdog():
        while True:
            time.sleep(0.01)
            with lock:
                axis.tick(time.monotonic())

    threading.Thread(target=watchdog, daemon=True).start()
    print(json.dumps(HELLO), flush=True)
    try:
        for line in sys.stdin.buffer:
            try:
                req = json.loads(line)
            except ValueError:
                req = None
            rid = req.get("id") if isinstance(req, dict) else None
            if type(rid) is not int or not 0 < rid < 2**64:
                print('{"error":"invalid request"}', flush=True)
                continue
            with lock:
                reply = axis.handle(req)
            print(json.dumps({"id": rid, **reply}), flush=True)
    finally:
        with lock:
            axis.stop("aborted", "runtime disconnected")


if __name__ == "__main__":
    main()
