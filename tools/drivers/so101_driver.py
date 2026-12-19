#!/usr/bin/env python3
"""Simulated SO-101 arm (5 joints + gripper on a Feetech STS3215 bus) for stdio JSONL v1.

Only the deterministic mock backend exists. There is no serial backend yet.
"""

import argparse
from dataclasses import dataclass
import json
import math
import os
import select
import time

POLL = 0.005
SETTLE = 0.03
STOP_TIMEOUT = 0.4
STILL = 0.005  # rad/s
TOL = 0.005  # rad
STALL_LOAD = 0.3
OVERLOAD = 1 << 5  # STS3215 status register overload bit
ACCEL_FULL = 40.0  # rad/s² that the mock reports as full load
COAST = 20.0  # 1/s velocity decay of an unpowered joint

# Motor IDs 1..6 and names follow LeRobot's SO-101 follower.
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
NAMES = ARM + ["gripper"]
GRIPPER = 5

# Revolute limits (rad) from TheRobotStudio SO-ARM100 so101_new_calib.urdf (Apache-2.0).
URDF_LIMITS = [
    [-1.91986, 1.91986],
    [-1.74533, 1.74533],
    [-1.69, 1.69],
    [-1.65806, 1.65806],
    [-2.74385, 2.84121],
    [-0.174533, 1.74533],
]

# Joint origins (xyz, rpy) along base_link -> gripper_frame_link in the same URDF.
# Every revolute axis is local z; the last entry is the fixed gripper_frame_joint.
CHAIN = [
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0)),
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),
    ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),
    ((5.55112e-17, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),
    ((-0.0079, -0.000218121, -0.0981274), (0, 3.14159, 0)),
]


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--mock", action="store_true", help="use the built-in simulated arm (required)")
    parser.add_argument("--simulated", action="store_true", help="declare simulated: true (required)")
    parser.add_argument(
        "--limits",
        type=json.loads,
        default=URDF_LIMITS,
        help="JSON array of six [lower,upper] rad pairs: five arm joints, then the gripper",
    )
    parser.add_argument("--joint-speed", type=float, default=0.5, help="peak joint speed [rad/s]")
    parser.add_argument("--joint-accel", type=float, default=1.5, help="peak joint acceleration [rad/s^2]")
    parser.add_argument("--stop-accel", type=float, default=6.0, help="braking acceleration [rad/s^2]")
    parser.add_argument("--deadman-ms", type=int, default=500)
    cfg = parser.parse_args(argv)
    if not cfg.mock:
        parser.error("no serial backend yet: only --mock is implemented")
    if not cfg.simulated:
        parser.error("--mock requires an explicit --simulated")
    if (
        not isinstance(cfg.limits, list)
        or len(cfg.limits) != len(NAMES)
        or not all(vector(pair, 2) and pair[0] < pair[1] for pair in cfg.limits)
    ):
        parser.error("expected six finite [lower,upper] pairs")
    if not all(math.isfinite(x) and x > 0 for x in (cfg.joint_speed, cfg.joint_accel, cfg.stop_accel)):
        parser.error("speeds and accelerations must be finite and positive")
    if cfg.stop_accel < cfg.joint_accel:
        parser.error("--stop-accel must be at least --joint-accel")
    if not 100 <= cfg.deadman_ms <= 10000:
        parser.error("deadman_ms must be in [100,10000]")
    return cfg


def vector(values, n):
    return (
        isinstance(values, list)
        and len(values) == n
        and all(type(x) in (int, float) and -1e308 < x < 1e308 for x in values)
    )


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rot_x(t):
    c, s = math.cos(t), math.sin(t)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def rot_y(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def tcp(q):
    """Nominal gripper frame position (m) in base_link for five arm angles."""
    rot, pos = rot_z(0), [0.0, 0.0, 0.0]
    for i, (xyz, (r, p, y)) in enumerate(CHAIN):
        pos = [pos[k] + sum(rot[k][j] * xyz[j] for j in range(3)) for k in range(3)]
        rot = matmul(rot, matmul(rot_z(y), matmul(rot_y(p), rot_x(r))))
        if i < len(q):
            rot = matmul(rot, rot_z(q[i]))
    return pos


@dataclass
class Sample:
    stamp: float
    pos: list
    vel: list
    load: list
    status: list


class MockBus:
    """Six position servos. Each tracks its goal with a trapezoidal profile
    limited by the last written speed and acceleration, like an STS3215."""

    def __init__(self, cfg):
        n = len(NAMES)
        self.pos = [min(hi, max(lo, 0.0)) for lo, hi in cfg.limits]
        self.vel = [0.0] * n
        self.load = [0.0] * n
        self.goal = self.pos.copy()
        self.speed = [cfg.joint_speed] * n
        self.accel = [cfg.joint_accel] * n
        self.torque = [True] * n
        self.status = [0] * n
        # Fault injection for tests.
        self.external = [0.0] * n  # extra load as a fraction of stall torque
        self.jaw_stop = None  # an object between the jaws at this gripper angle
        self.link_down = False
        self.stamp = None

    def check_link(self):
        if self.link_down:
            raise OSError("no status packet")

    def read(self, now):
        self.check_link()
        if self.stamp is not None:
            while now - self.stamp > 1e-9:
                dt = min(POLL, now - self.stamp)
                self.step(dt)
                self.stamp += dt
        self.stamp = now
        return Sample(now, self.pos.copy(), self.vel.copy(), self.load.copy(), self.status.copy())

    def write(self, goals):
        """goals: {index: (position, speed, accel)}, like one sync write."""
        self.check_link()
        for i, (pos, speed, accel) in goals.items():
            self.goal[i], self.speed[i], self.accel[i] = pos, speed, accel

    def enable(self):
        """Torque on with the goal at the present position, as after overload."""
        self.check_link()
        for i in range(len(NAMES)):
            if self.external[i] < 1:
                self.goal[i] = self.pos[i]
                self.torque[i] = True
                self.status[i] = 0

    def step(self, dt):
        for i in range(len(NAMES)):
            x, v = self.pos[i], self.vel[i]
            if self.torque[i]:
                # Fastest speed that still stops at the goal in whole steps of a·dt.
                dv = self.accel[i] * dt
                d = self.goal[i] - x
                brake = dv * (math.sqrt(0.25 + 2 * abs(d) / (dv * dt)) - 0.5)
                new = v + max(-dv, min(dv, math.copysign(min(self.speed[i], brake), d) - v))
                x += new * dt
                if abs(self.goal[i] - x) <= dv * dt and abs(new) <= dv:
                    x, new = self.goal[i], 0.0
            else:
                new = v * max(0.0, 1 - COAST * dt)
                x += new * dt
            load = abs(new - v) / dt / ACCEL_FULL + self.external[i]
            if i == GRIPPER and self.jaw_stop is not None and x < self.jaw_stop:
                x, new = self.jaw_stop, 0.0
                load += 0.5 if self.torque[i] and self.goal[i] < x else 0
            if self.external[i] >= 1:
                self.torque[i] = False
                self.status[i] |= OVERLOAD
            self.pos[i], self.vel[i], self.load[i] = x, new, min(1.0, load)


class Driver:
    def __init__(self, cfg, bus, clock=time.monotonic, sleep=time.sleep):
        self.cfg, self.io = cfg, bus
        self.clock, self.sleep = clock, sleep
        self.goals = {}
        self.active = self.fault = self.stop_at = None
        self.stopped = True
        self.last_rx = clock()
        self.sample = bus.read(self.last_rx)

    # Feedback predicates.

    def in_limits(self, values, slack=0.0):
        return all(lo - slack <= x <= hi + slack for x, (lo, hi) in zip(values, self.cfg.limits))

    def still(self):
        return max(map(abs, self.sample.vel)) < STILL

    def holding(self):
        return all(abs(x - h) <= TOL for x, h in zip(self.sample.pos, self.hold))

    # Handshake and observation.

    def hello(self):
        q = self.sample.pos[: len(ARM)]
        lo, hi = self.cfg.limits[0]
        q[0] += min(0.1, hi - q[0]) if hi - q[0] >= q[0] - lo else -min(0.1, q[0] - lo)
        probe = {"command": "move_j", "args": {"q": q}}
        return {
            "op": "hello",
            "version": 1,
            "driver": "so101",
            "robot": "so101-mock",
            "deadman_ms": self.cfg.deadman_ms,
            "capabilities": {
                "commands": [
                    {"name": "move_j", "resumable": True},
                    {"name": "grip", "resumable": False, "result_key": "gripper"},
                ],
                "observations": ["state"],
                "probe": {"start": probe, "conflict": probe, "hold_pos": "/tcp/pos"},
                "recover": True,
                "simulated": True,
            },
        }

    def gripper(self):
        s = self.sample
        return {"pos": s.pos[GRIPPER], "load": s.load[GRIPPER]}

    def state(self):
        s, n = self.sample, len(ARM)
        return {
            "joints": {"names": ARM, "pos": s.pos[:n], "vel": s.vel[:n], "load": s.load[:n]},
            "gripper": self.gripper(),
            "tcp": {"pos": tcp(s.pos[:n])},
        }

    # Stop and fault handling share one path: freeze every goal at the measured position.

    def stop(self):
        self.stop_at = self.clock()
        self.settled_at = None
        self.stopped = self.written = False
        self.write_hold()

    def write_hold(self):
        # Freeze at a fresh reading; a stale one would drive the arm back.
        brake = self.cfg.stop_accel
        try:
            self.sample = self.io.read(self.clock())
            self.hold = self.sample.pos.copy()
            self.io.write({i: (x, self.cfg.joint_speed, brake) for i, x in enumerate(self.hold)})
            self.written = True
        except OSError:
            pass

    def fail(self, kind, reason):
        if self.fault and (self.fault[0] == "fatal" or kind == "recoverable"):
            return
        first = self.fault is None
        self.fault = kind, reason
        if self.active:
            self.goals[self.active].update(status="aborted", message=reason)
            self.active = None
        if first:
            self.stop()

    def confirm_stop(self, now, fresh):
        # A canceled goal must hold its frozen position. An unpowered joint after
        # an overload cannot, so a fault only needs every joint at rest.
        ok = fresh and self.written and self.still() and (self.fault is not None or self.holding())
        if not ok:
            self.settled_at = None
        elif self.settled_at is None:
            self.settled_at = now
        if ok and now - self.settled_at >= SETTLE:
            self.stopped = True
            if self.active:
                self.finish("canceled", message="joints holding")
        elif now - self.stop_at >= STOP_TIMEOUT:
            self.fail("fatal", "stop not confirmed")

    def finish(self, status, **fields):
        self.goals[self.active].update(status=status, **fields)
        self.active = None

    def watchdog(self):
        expired = self.clock() - self.last_rx >= self.cfg.deadman_ms / 1000
        if expired and (not self.fault or self.fault[0] != "fatal"):
            self.fail("fatal", "deadman timeout")

    def tick(self):
        self.watchdog()
        now = self.clock()
        try:
            self.sample = self.io.read(now)
            fresh = True
        except OSError as e:
            fresh = False
            self.fail("recoverable", f"serial bus error: {e}")
        self.watchdog()
        if fresh:
            bad = [name for name, st in zip(NAMES, self.sample.status) if st]
            if bad:
                self.fail("recoverable", "servo protection tripped: " + ", ".join(bad))
            elif not self.in_limits(self.sample.pos, TOL):
                self.fail("fatal", "joint outside soft limits")
        if self.stop_at is not None and not self.stopped:
            if fresh and not self.written:
                self.write_hold()
            self.confirm_stop(now, fresh)
        elif self.active:
            self.progress(now)

    def progress(self, now):
        if now >= self.deadline:
            self.fail("fatal", "motion timed out")
            return
        s = self.sample
        if s.stamp <= self.started or not self.still():
            return
        if self.command == "move_j":
            if all(abs(x - q) <= TOL for x, q in zip(s.pos, self.target)):
                self.finish("succeeded")
        else:
            # Closing on an object stalls the jaw short of its target.
            holding = s.pos[GRIPPER] > self.target and s.load[GRIPPER] >= STALL_LOAD
            if holding or abs(s.pos[GRIPPER] - self.target) <= TOL:
                self.finish("succeeded", result={**self.gripper(), "holding": holding})

    # Commands.

    def start(self, command, args):
        if self.active or not self.still():
            return {"error": "busy or not stationary"}
        if not isinstance(args, dict):
            return {"error": "expected args object"}
        now, cfg = self.clock(), self.cfg
        if command == "move_j":
            if set(args) != {"q"} or not vector(args["q"], len(ARM)):
                return {"error": "expected q: five finite joint angles [rad]"}
            q = [float(x) for x in args["q"]]
            if not self.in_limits(q):
                return {"error": "joint target outside soft limits"}
            delta = [b - a for a, b in zip(self.sample.pos, q)]
            distance = max(map(abs, delta))
            # Symmetric trapezoid with a quarter of the time per ramp:
            # peak speed 4D/3T, acceleration 16D/3T². Keep probes interruptible.
            duration = max(
                1 + cfg.deadman_ms / 1000,
                4 * distance / (3 * cfg.joint_speed),
                math.sqrt(16 * distance / (3 * cfg.joint_accel)),
            )
            goals = {
                i: (q[i], 4 * abs(d) / (3 * duration), 16 * abs(d) / (3 * duration**2))
                for i, d in enumerate(delta)
                if d
            }
            self.target = q
        elif command == "grip":
            if set(args) != {"action"} or args["action"] not in ("open", "close"):
                return {"error": "grip: expected only action (open or close)"}
            lo, hi = cfg.limits[GRIPPER]
            self.target = hi if args["action"] == "open" else lo
            distance = abs(self.target - self.sample.pos[GRIPPER])
            duration = 4 * distance / (3 * cfg.joint_speed) + math.sqrt(16 * distance / (3 * cfg.joint_accel))
            goals = {GRIPPER: (self.target, cfg.joint_speed, cfg.joint_accel)}
        else:
            return {"error": "unsupported command"}
        try:
            self.io.write(goals)
        except OSError as e:
            self.fail("recoverable", f"serial bus error: {e}")
            return {"error": self.fault[1], "fault": self.fault[0]}
        gid = str(len(self.goals) + 1)
        self.goals[gid] = {"status": "executing"}
        self.active, self.command = gid, command
        self.started, self.deadline = now, now + duration + 2
        self.stop_at = None
        return {"goal_id": gid}

    def cancel(self, gid):
        if gid == self.active:
            self.stop()
        while (gid == self.active or (self.fault and not self.stopped)) and (
            not self.fault or self.fault[0] == "recoverable"
        ):
            self.sleep(POLL)
            self.tick()
        if self.fault and (self.fault[0] == "fatal" or not self.stopped):
            return self.fault_reply()
        return dict(self.goals[gid])

    def recover(self):
        if not self.fault:
            return {"ok": True}
        if self.fault[0] == "fatal" or not self.stopped:
            return self.fault_reply("cannot recover: ")
        try:
            self.io.enable()
        except OSError as e:
            return {"error": f"cannot recover: serial bus error: {e}", "fault": "recoverable"}
        self.fault, self.stop_at = None, None
        self.stop()
        end = self.clock() + STOP_TIMEOUT
        while not self.fault and not self.stopped and self.clock() < end:
            self.sleep(POLL)
            self.tick()
        if self.fault or not self.stopped:
            self.fail("recoverable", "joints not holding after recover")
            return self.fault_reply("recover failed: ")
        return {"ok": True}

    def fault_reply(self, prefix=""):
        kind, reason = self.fault
        return {"error": prefix + reason, "fault": kind}

    def handle(self, req):
        op, gid = req.get("op"), req.get("goal_id")
        self.tick()
        if op in ("goal", "cancel") and (not isinstance(gid, str) or gid not in self.goals):
            return {"error": "unknown goal"}
        if op == "goal":
            return dict(self.goals[gid])
        if op == "cancel":
            return self.cancel(gid)
        if op == "recover":
            return self.recover()
        if self.fault:
            return self.fault_reply()
        if op == "alive":
            return {"ok": True}
        if op == "observe" and req.get("what") == "state" and req.get("args") == {}:
            return {"data": self.state()}
        if op == "start":
            return self.start(req.get("command"), req.get("args"))
        return {"error": "unsupported request"}

    def shutdown(self):
        self.fail("fatal", "stdin EOF")
        end = self.clock() + STOP_TIMEOUT
        while not self.stopped and self.clock() < end:
            self.sleep(POLL)
            self.tick()


def respond(driver, line):
    try:
        req = json.loads(line)
    except (ValueError, RecursionError):
        return {"error": "invalid json"}
    rid = req.get("id") if isinstance(req, dict) else None
    if type(rid) is not int or not 0 < rid < 2**64:
        return {"error": "missing integer id"}
    # Any valid request is a heartbeat, including one the driver refuses.
    driver.watchdog()
    driver.last_rx = driver.clock()
    return {"id": rid, **driver.handle(req)}


def encode(reply):
    return (json.dumps(reply, allow_nan=False) + "\n").encode()


def serve(driver, output):
    # Never let a partial line or a blocked stdout pipe stall the watchdog.
    os.set_blocking(output, False)
    pending = encode(driver.hello())
    buf = b""
    driver.last_rx = driver.clock()
    while True:
        readable, writable, _ = select.select([0], [output] if pending else [], [], POLL)
        if writable:
            pending = pending[os.write(output, pending) :]
        if readable:
            chunk = os.read(0, 65536)
            if not chunk:
                return
            buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            pending += encode(respond(driver, line))
        driver.tick()
        if len(buf) + len(pending) > 1024 * 1024:
            raise RuntimeError("stdio backlog exceeded 1 MiB")


def main():
    cfg = options()
    driver = Driver(cfg, MockBus(cfg))
    try:
        serve(driver, 1)
    finally:
        driver.shutdown()


if __name__ == "__main__":
    main()
