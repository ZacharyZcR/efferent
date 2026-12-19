#!/usr/bin/env python3
"""LeRobot-style Robot bridge for stdio JSONL v1.

Mock-only, never tested on physical hardware. The bridge drives a robot behind
a small adapter shaped like the LeRobot ``Robot`` interface. Only the built-in
deterministic mock adapter exists: no code path opens a serial, USB, CAN or
network port, and nothing imports ``lerobot`` or a vendor SDK.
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
VEL_WINDOW = 0.01  # s between the positions that estimate velocity
SERVO_SPEED = 3.0  # rad/s, mock servo limit
SERVO_ACCEL = 10.0  # rad/s², mock servo limit, also its braking rate
SERVO_GAIN = 50.0  # 1/s, mock servo position loop
COAST = 20.0  # 1/s velocity decay of an unpowered mock joint
H = math.pi / 2
Z = (0, 0, 0)


@dataclass(frozen=True)
class Arm:
    """One arm of a preset. Motor names are the LeRobot keys without ``.pos``."""

    name: str  # key under state.tcp
    joints: tuple  # move_j order
    limits: tuple  # (lower, upper) rad per joint
    chain: tuple  # URDF-style (xyz, rpy) origin per joint, then the fixed tool frame; axes are local z
    gripper: str
    gripper_limits: tuple  # (closed, open) rad


SO101 = Arm(
    "arm",
    ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
    # Limits and origins from TheRobotStudio SO-ARM100 so101_new_calib.urdf (Apache-2.0).
    ((-1.91986, 1.91986), (-1.74533, 1.74533), (-1.69, 1.69), (-1.65806, 1.65806), (-2.74385, 2.84121)),
    (
        ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),
        ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0)),
        ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),
        ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),
        ((5.55112e-17, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),
        ((-0.0079, -0.000218121, -0.0981274), (0, 3.14159, 0)),
    ),
    "gripper",
    (-0.174533, 1.74533),
)

# The remaining presets use nominal placeholder geometry and limits for the mock.
MOCK_5DOF = Arm(
    "arm",
    SO101.joints,
    ((-1.57, 1.57), (-1.57, 1.57), (-1.57, 1.57), (-1.57, 1.57), (-2.6, 2.6)),
    (
        ((0, 0, 0.05), Z),
        ((0, 0, 0.03), (H, 0, 0)),
        ((0, 0.11, 0), Z),
        ((0.1, 0, 0), Z),
        ((0.03, 0, 0), (0, H, 0)),
        ((0, 0, 0.05), Z),
    ),
    "gripper",
    (0.0, 1.5),
)


def mock_6dof(side, x, yaw):
    names = ("waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate")
    return Arm(
        side,
        tuple(f"{side}_{name}" for name in names),
        ((-3.1, 3.1), (-1.85, 1.25), (-1.76, 1.6), (-3.1, 3.1), (-1.86, 2.23), (-3.1, 3.1)),
        (
            ((x, 0, 0.079), (0, 0, yaw)),
            ((0, 0, 0.048), (H, 0, 0)),
            ((0.06, 0.3, 0), Z),
            ((0.2, 0, 0), (0, H, 0)),
            ((0, 0, 0.1), (0, -H, 0)),
            ((0.065, 0, 0), (0, H, 0)),
            ((0, 0, 0.1), Z),
        ),
        f"{side}_gripper",
        (0.0, 1.5),
    )


MOCK_7DOF = Arm(
    "arm",
    tuple(f"joint_{i}" for i in range(1, 8)),
    ((-1.4, 1.4), (-1.5, 1.5), (-2.8, 2.8), (-0.1, 2.4), (-2.8, 2.8), (-1.5, 1.5), (-2.8, 2.8)),
    (
        ((0, 0, 0.0625), Z),
        ((0, 0, 0.06), (H, 0, 0)),
        ((0, 0.03, 0), (-H, 0, 0)),
        ((0, 0, 0.22), (H, 0, 0)),
        ((0.03, 0, 0), (0, H, 0)),
        ((0, 0, 0.2), (0, -H, 0)),
        ((0.03, 0, 0), (0, H, 0)),
        ((0, 0, 0.1), Z),
    ),
    "gripper",
    (0.0, 1.0),
)

PRESETS = {
    "so101": (SO101,),
    "mock_5dof": (MOCK_5DOF,),
    "mock_bimanual": (mock_6dof("left", -0.469, 0), mock_6dof("right", 0.469, math.pi)),
    "mock_7dof": (MOCK_7DOF,),
}


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--preset", choices=sorted(PRESETS), default="so101")
    parser.add_argument("--mock", action="store_true", help="use the built-in mock robot (required)")
    parser.add_argument("--simulated", action="store_true", help="declare simulated: true (required)")
    parser.add_argument("--joint-speed", type=float, default=0.5, help="peak joint speed [rad/s]")
    parser.add_argument("--joint-accel", type=float, default=1.5, help="peak joint acceleration [rad/s^2]")
    parser.add_argument("--deadman-ms", type=int, default=500)
    cfg = parser.parse_args(argv)
    if not (cfg.mock and cfg.simulated):
        parser.error("mock-only bridge: there is no hardware backend; pass --mock --simulated")
    if not all(math.isfinite(x) and x > 0 for x in (cfg.joint_speed, cfg.joint_accel)):
        parser.error("joint speed and acceleration must be finite and positive")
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


def forward(chain, q):
    """Nominal tool frame position (m) in the robot base frame."""
    rot, pos = rot_z(0), [0.0, 0.0, 0.0]
    for i, (xyz, (r, p, y)) in enumerate(chain):
        pos = [pos[k] + sum(rot[k][j] * xyz[j] for j in range(3)) for k in range(3)]
        rot = matmul(rot, matmul(rot_z(y), matmul(rot_y(p), rot_x(r))))
        if i < len(q):
            rot = matmul(rot, rot_z(q[i]))
    return pos


def fraction(t, duration):
    """Covered fraction of a symmetric trapezoid with a quarter of the duration per ramp."""
    t = min(max(t, 0.0), duration)
    accel = 16 / (3 * duration**2)
    if t < duration / 4:
        return accel * t * t / 2
    if t > 3 * duration / 4:
        return 1 - accel * (duration - t) ** 2 / 2
    return 1 / 6 + 4 * (t - duration / 4) / (3 * duration)


class Topology:
    def __init__(self, arms):
        self.arms = arms
        self.joints = [j for arm in arms for j in arm.joints]
        self.grippers = [arm.gripper for arm in arms]
        self.motors = self.joints + self.grippers
        self.limits = [lim for arm in arms for lim in arm.limits] + [arm.gripper_limits for arm in arms]

    def tcp(self, q):
        out, start = {}, 0
        for arm in self.arms:
            out[arm.name] = {"pos": forward(arm.chain, q[start : start + len(arm.joints)])}
            start += len(arm.joints)
        return out


class MockRobot:
    """Deterministic stand-in for a LeRobot ``Robot``. Each motor is a position
    servo that tracks its last goal with limited speed and acceleration."""

    def __init__(self, topo, clock):
        n = len(topo.motors)
        self.index = {name: i for i, name in enumerate(topo.motors)}
        self.clock = clock
        self.pos = [min(hi, max(lo, 0.0)) for lo, hi in topo.limits]
        self.vel = [0.0] * n
        self.goal = self.pos.copy()
        self.torque = [True] * n
        self.overload = [False] * n
        # Fault injection for tests.
        self.external = [0.0] * n  # extra load as a fraction of stall torque; 1 trips overload
        self.jaw_stop = {}  # gripper name -> angle of an object between the jaws
        self.link_down = False
        self.connected = False
        self.stamp = None

    # The adapter protocol: connect, disconnect, get_observation, send_action, clear_fault.

    def connect(self):
        self.connected = True
        self.stamp = self.clock()

    def disconnect(self):
        self.connected = False

    def get_observation(self):
        self.advance()
        obs = {f"{name}.pos": self.pos[i] for name, i in self.index.items()}
        obs.update({f"{name}.overload": 1.0 for name, i in self.index.items() if self.overload[i]})
        return obs

    def send_action(self, action):
        self.advance()
        for key, x in action.items():
            self.goal[self.index[key.removesuffix(".pos")]] = x
        return dict(action)

    def clear_fault(self):
        """Torque back on with the goal at the present position."""
        self.advance()
        for i in range(len(self.pos)):
            if self.external[i] < 1:
                self.goal[i], self.torque[i], self.overload[i] = self.pos[i], True, False

    # Simulation.

    def advance(self):
        if not self.connected or self.link_down:
            raise ConnectionError("no status packet")
        now = self.clock()
        while now - self.stamp > 1e-9:
            dt = min(POLL, now - self.stamp)
            self.step(dt)
            self.stamp += dt
        self.stamp = now

    def step(self, dt):
        dv = SERVO_ACCEL * dt
        for name, i in self.index.items():
            x, v = self.pos[i], self.vel[i]
            if self.torque[i]:
                # Proportional position loop behind speed and acceleration limits.
                want = max(-SERVO_SPEED, min(SERVO_SPEED, SERVO_GAIN * (self.goal[i] - x)))
                v += max(-dv, min(dv, want - v))
                x += v * dt
                if abs(self.goal[i] - x) <= dv * dt and abs(v) <= dv:
                    x, v = self.goal[i], 0.0
            else:
                v *= max(0.0, 1 - COAST * dt)
                x += v * dt
            stop = self.jaw_stop.get(name)
            if stop is not None and x < stop:
                x, v = stop, 0.0
            if self.external[i] >= 1:
                self.torque[i], self.overload[i] = False, True
            self.pos[i], self.vel[i] = x, v


@dataclass
class Profile:
    command: str
    motors: list  # indices into the topology's motors
    start: list
    target: list
    t0: float
    duration: float
    deadline: float
    closing: bool  # a grip close may stall on an object short of its target


class Bridge:
    def __init__(self, cfg, topo, robot, clock=time.monotonic, sleep=time.sleep):
        self.cfg, self.topo, self.robot = cfg, topo, robot
        self.clock, self.sleep = clock, sleep
        self.goals = {}
        self.active = self.fault = self.stop_at = None
        self.stopped = True
        robot.connect()
        self.last_rx = clock()
        self.vel = [0.0] * len(topo.motors)
        self.pos, self.tripped = self.read()
        self.stamp = self.last_rx
        self.ref = self.stamp, self.pos

    # Feedback.

    def read(self):
        obs = self.robot.get_observation()
        pos = [float(obs[f"{name}.pos"]) for name in self.topo.motors]
        if not all(map(math.isfinite, pos)):
            raise ValueError("non-finite position")
        return pos, [name for name in self.topo.motors if obs.get(f"{name}.overload")]

    def refresh(self):
        """Read a fresh sample. LeRobot reports positions only, so velocity is a
        difference over at least VEL_WINDOW."""
        try:
            pos, tripped = self.read()
        except OSError as e:
            self.fail("recoverable", f"bus error: {e}")
            return False
        except (KeyError, TypeError, ValueError) as e:
            self.fail("fatal", f"invalid observation: {e}")
            return False
        now = self.clock()
        then, old = self.ref
        if now - then >= VEL_WINDOW:
            self.vel = [(x - o) / (now - then) for x, o in zip(pos, old)]
            self.ref = now, pos
        self.stamp, self.pos, self.tripped = now, pos, tripped
        return True

    def send(self, goals):
        try:
            self.robot.send_action({f"{self.topo.motors[i]}.pos": x for i, x in goals.items()})
            return True
        except OSError as e:
            self.fail("recoverable", f"bus error: {e}")
            return False

    def in_limits(self, values, slack=0.0):
        return all(lo - slack <= x <= hi + slack for x, (lo, hi) in zip(values, self.topo.limits))

    def still(self):
        return max(map(abs, self.vel)) < STILL

    def holding(self):
        return all(abs(x - h) <= TOL for x, h in zip(self.pos, self.hold))

    # Handshake and observation.

    def hello(self):
        q = self.pos[: len(self.topo.joints)]
        lo, hi = self.topo.limits[0]
        q[0] += min(0.1, hi - q[0]) if hi - q[0] >= q[0] - lo else -min(0.1, q[0] - lo)
        probe = {"command": "move_j", "args": {"q": q}}
        return {
            "op": "hello",
            "version": 1,
            "driver": "lerobot",
            "robot": f"{self.cfg.preset}-mock",
            "deadman_ms": self.cfg.deadman_ms,
            "capabilities": {
                "commands": [
                    {"name": "move_j", "resumable": True},
                    {"name": "grip", "resumable": False, "result_key": "gripper"},
                ],
                "observations": ["state"],
                "probe": {
                    "start": probe,
                    "conflict": probe,
                    "hold_pos": f"/tcp/{self.topo.arms[0].name}/pos",
                },
                "recover": True,
                "simulated": True,
            },
        }

    def state(self):
        n = len(self.topo.joints)
        return {
            "joints": {"names": self.topo.joints, "pos": self.pos[:n], "vel": self.vel[:n]},
            "grippers": {name: {"pos": x} for name, x in zip(self.topo.grippers, self.pos[n:])},
            "tcp": self.topo.tcp(self.pos[:n]),
        }

    # Cancel, deadman, EOF and every fault share one hold: freeze all goals at a fresh reading.

    def stop(self):
        self.stop_at = self.clock()
        self.settled_at = None
        self.stopped = self.written = False
        self.write_hold()

    def write_hold(self):
        # A stale reading would drive the arm back.
        if self.refresh():
            self.hold = self.pos.copy()
            self.written = self.send(dict(enumerate(self.hold)))

    def fail(self, kind, reason):
        if self.fault and (self.fault[0] == "fatal" or kind == "recoverable"):
            return
        first = self.fault is None
        self.fault = kind, reason
        if self.active:
            self.finish("aborted", message=reason)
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
        fresh = self.refresh()
        self.watchdog()
        if fresh and self.tripped:
            self.fail("recoverable", "servo protection tripped: " + ", ".join(self.tripped))
        elif fresh and not self.in_limits(self.pos, TOL):
            self.fail("fatal", "joint outside soft limits")
        if self.stop_at is not None and not self.stopped:
            if fresh and not self.written:
                self.write_hold()
            self.confirm_stop(now, fresh)
        elif self.active:
            self.progress(now)

    def progress(self, now):
        p = self.profile
        if now >= p.deadline:
            self.fail("fatal", "motion timed out")
            return
        f = fraction(now - p.t0, p.duration)
        if not self.send({i: p.start[i] + f * (p.target[i] - p.start[i]) for i in p.motors}):
            return
        if now - p.t0 < p.duration or not self.still():
            return
        blocked = [i for i in p.motors if abs(self.pos[i] - p.target[i]) > TOL]
        if blocked and not p.closing:
            return
        if p.command == "move_j":
            self.finish("succeeded")
        else:
            names = self.topo.motors
            self.finish("succeeded", result={names[i]: {"pos": self.pos[i], "holding": i in blocked} for i in p.motors})

    # Commands.

    def start(self, command, args):
        if self.active or not self.still():
            return {"error": "busy or not stationary"}
        if not isinstance(args, dict):
            return {"error": "expected args object"}
        topo, target, closing = self.topo, self.pos.copy(), False
        if command == "move_j":
            n = len(topo.joints)
            if set(args) != {"q"} or not vector(args["q"], n):
                return {"error": f"expected q: {n} finite joint angles [rad]"}
            motors = list(range(n))
            target[:n] = [float(x) for x in args["q"]]
            if not self.in_limits(target):
                return {"error": "joint target outside soft limits"}
        elif command == "grip":
            names = [args["gripper"]] if "gripper" in args else topo.grippers
            if (
                not {"action"} <= set(args) <= {"action", "gripper"}
                or args["action"] not in ("open", "close")
                or any(name not in topo.grippers for name in names)
            ):
                return {"error": "grip: expected action (open or close) and optionally a gripper name"}
            closing = args["action"] == "close"
            motors = [topo.motors.index(name) for name in names]
            for i in motors:
                target[i] = topo.limits[i][0 if closing else 1]
        else:
            return {"error": "unsupported command"}
        distance = max(abs(target[i] - self.pos[i]) for i in motors)
        # Peak speed 4D/3T and acceleration 16D/3T². Keep probes interruptible.
        cfg = self.cfg
        duration = max(
            1 + cfg.deadman_ms / 1000,
            4 * distance / (3 * cfg.joint_speed),
            math.sqrt(16 * distance / (3 * cfg.joint_accel)),
        )
        now = self.clock()
        self.profile = Profile(command, motors, self.pos.copy(), target, now, duration, now + duration + 2, closing)
        gid = str(len(self.goals) + 1)
        self.goals[gid] = {"status": "executing"}
        self.active, self.stop_at = gid, None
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
            self.robot.clear_fault()
        except OSError as e:
            return {"error": f"cannot recover: bus error: {e}", "fault": "recoverable"}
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


def respond(bridge, line):
    try:
        req = json.loads(line)
    except (ValueError, RecursionError):
        return {"error": "invalid json"}
    rid = req.get("id") if isinstance(req, dict) else None
    if type(rid) is not int or not 0 < rid < 2**64:
        return {"error": "missing integer id"}
    # Any valid request is a heartbeat, including one the bridge refuses.
    bridge.watchdog()
    bridge.last_rx = bridge.clock()
    return {"id": rid, **bridge.handle(req)}


def encode(reply):
    return (json.dumps(reply, allow_nan=False) + "\n").encode()


def serve(bridge, output):
    # Never let a partial line or a blocked stdout pipe stall the watchdog.
    os.set_blocking(output, False)
    pending = encode(bridge.hello())
    buf = b""
    bridge.last_rx = bridge.clock()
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
            pending += encode(respond(bridge, line))
        bridge.tick()
        if len(buf) + len(pending) > 1024 * 1024:
            raise RuntimeError("stdio backlog exceeded 1 MiB")


def main():
    cfg = options()
    topo = Topology(PRESETS[cfg.preset])
    robot = MockRobot(topo, time.monotonic)
    bridge = Bridge(cfg, topo, robot)
    try:
        serve(bridge, 1)
    finally:
        bridge.shutdown()
        robot.disconnect()


if __name__ == "__main__":
    main()
