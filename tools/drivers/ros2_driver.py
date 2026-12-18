#!/usr/bin/env python3
"""ROS 2 FollowJointTrajectory and optional Twist bridge for stdio JSONL v1."""

import argparse
from dataclasses import dataclass
import json
import math
import os
import select
import sys
import time

POLL = 0.005
MAX_AGE = 0.25
STOP_TIMEOUT = 0.8
BRAKE_WINDOW = 0.2
SEGMENT = 0.5
ZERO = (0.0, 0.0)


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--action", default="/joint_trajectory_controller/follow_joint_trajectory")
    parser.add_argument("--joint-states", default="/joint_states")
    parser.add_argument("--joints", default="joint1,joint2,joint3")
    parser.add_argument(
        "--limits", type=json.loads, default=argparse.SUPPRESS, help="JSON array of [lower,upper] rad pairs"
    )
    parser.add_argument("--joint-speed", type=float, default=0.2)
    parser.add_argument("--joint-accel", type=float, default=0.5)
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--cmd-vel", default="/cmd_vel")
    parser.add_argument("--odom", default="/odom")
    parser.add_argument("--tf", nargs=2, metavar=("BASE", "TOOL"))
    parser.add_argument("--deadman-ms", type=int, default=1000)
    parser.add_argument("--simulated", action="store_true")
    parser.add_argument("--mock", action="store_true")
    cfg = parser.parse_args(argv)
    cfg.joints = [name.strip() for name in cfg.joints.split(",")]
    n = len(cfg.joints)
    if not all(cfg.joints) or len(set(cfg.joints)) != n:
        parser.error("expected unique, nonempty joint names")
    if not hasattr(cfg, "limits"):
        cfg.limits = [[-math.pi, math.pi] for _ in cfg.joints]
    if (
        not isinstance(cfg.limits, list)
        or len(cfg.limits) != n
        or not all(vector(pair, 2) and pair[0] < pair[1] for pair in cfg.limits)
    ):
        parser.error("expected one finite [lower,upper] pair per joint")
    if not all(math.isfinite(x) and x > 0 for x in (cfg.joint_speed, cfg.joint_accel)):
        parser.error("joint speed and acceleration must be finite and positive")
    if not 100 <= cfg.deadman_ms <= 10000:
        parser.error("deadman_ms must be in [100,10000]")
    if cfg.tf and cfg.mock:
        parser.error("TF requires ROS 2")
    return cfg


def vector(values, n):
    return (
        isinstance(values, list)
        and len(values) == n
        and all(type(x) in (int, float) and -1e308 < x < 1e308 for x in values)
    )


@dataclass
class Joints:
    stamp: float
    pos: list
    vel: list

    def still(self):
        return max(map(abs, self.vel)) < 0.005


@dataclass
class Base:
    stamp: float
    x: float
    y: float
    yaw: float
    linear: float
    angular: float

    def still(self):
        return self.linear < 0.002 and self.angular < 0.005

    def pose(self):
        return [self.x, self.y, self.yaw]

    def displacement(self, origin, turning):
        if turning:
            return math.remainder(self.yaw - origin.yaw, math.tau)
        return (self.x - origin.x) * math.cos(origin.yaw) + (self.y - origin.y) * math.sin(origin.yaw)


def joint_sample(msg, names, stamp):
    index = {name: i for i, name in enumerate(msg.name)}
    if len(index) != len(msg.name) or len(msg.position) != len(index) or len(msg.velocity) != len(index):
        raise ValueError("missing or ambiguous JointState data")
    pos = [msg.position[index[name]] for name in names]
    vel = [msg.velocity[index[name]] for name in names]
    if not all(map(math.isfinite, pos + vel)):
        raise ValueError("non-finite JointState")
    return Joints(stamp, pos, vel)


def base_sample(msg, stamp):
    pose, twist = msg.pose.pose, msg.twist.twist
    p, q = pose.position, pose.orientation
    v, w = twist.linear, twist.angular
    if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1, abs_tol=0.001):
        raise ValueError("invalid odometry quaternion")
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    linear, angular = math.hypot(v.x, v.y, v.z), math.hypot(w.x, w.y, w.z)
    if not all(map(math.isfinite, [p.x, p.y, yaw, linear, angular])):
        raise ValueError("non-finite odometry")
    return Base(stamp, p.x, p.y, yaw, linear, angular)


class RosBackend:
    """Only this adapter imports ROS. All action operations are asynchronous."""

    def __init__(self, cfg):
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState

        self.cfg = cfg
        rclpy.init(args=[])
        self.node = rclpy.create_node(
            "efferent_bridge", parameter_overrides=[Parameter("use_sim_time", value=cfg.simulated)]
        )
        self.client = ActionClient(self.node, FollowJointTrajectory, cfg.action)
        self.joints = self.base = self.tcp = None
        self.pending = self.result = None
        self.node.create_subscription(JointState, cfg.joint_states, self.on_joints, qos_profile_sensor_data)
        if cfg.drive:
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry

            self.pub = self.node.create_publisher(Twist, cfg.cmd_vel, 1)
            self.node.create_subscription(Odometry, cfg.odom, self.on_odom, qos_profile_sensor_data)
        if cfg.tf:
            from tf2_ros import Buffer, TransformListener

            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self.node)
        self.last_clock = 0
        self.clock_at = None
        self.last_stamp = {}

    def stamp(self, msg, stream=None):
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - ns) / 1e9
        if ns <= 0 or not -0.05 <= age <= MAX_AGE:
            raise ValueError("missing or stale ROS timestamp")
        if stream:
            if ns <= self.last_stamp.get(stream, 0):
                raise ValueError("non-advancing feedback timestamp")
            self.last_stamp[stream] = ns
        return time.monotonic() - max(0, age)

    def on_joints(self, msg):
        try:
            self.joints = joint_sample(msg, self.cfg.joints, self.stamp(msg, "joints"))
        except (KeyError, ValueError):
            self.joints = None

    def on_odom(self, msg):
        try:
            self.base = base_sample(msg, self.stamp(msg, "odom"))
        except ValueError:
            self.base = None

    def read_tf(self):
        from rclpy.time import Time
        from tf2_ros import TransformException

        try:
            msg = self.buffer.lookup_transform(*self.cfg.tf, Time())
            self.stamp(msg)
            p, q = msg.transform.translation, msg.transform.rotation
            if all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))):
                return {"pos": [p.x, p.y, p.z], "quat_xyzw": [q.x, q.y, q.z, q.w]}
        except (TransformException, ValueError):
            pass
        return None

    def poll(self, now):
        import rclpy

        for _ in range(6):
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.cfg.tf:
            self.tcp = self.read_tf()
        stamp = self.node.get_clock().now().nanoseconds
        if stamp > self.last_clock:
            if self.last_clock:
                self.clock_at = now
            self.last_clock = stamp
        if self.pending is not None and self.pending.done():
            self.handle = self.pending.result()
            self.pending = None
            if self.handle.accepted:
                if self.stopping:
                    self.handle.cancel_goal_async()
                self.result = self.handle.get_result_async()
            else:
                self.status = "rejected"
        if self.result is not None and self.result.done():
            from action_msgs.msg import GoalStatus

            response = self.result.result()
            self.result = None
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                self.status = "succeeded" if response.result.error_code == 0 else "failed"
            elif response.status == GoalStatus.STATUS_CANCELED:
                self.status = "canceled"
            elif response.status == GoalStatus.STATUS_ABORTED:
                self.status = "aborted"
            else:
                raise RuntimeError("unknown trajectory result")

    def ready(self, now):
        return (
            self.client.server_is_ready()
            and (not self.cfg.drive or self.pub.get_subscription_count() > 0)
            and (not self.cfg.tf or self.tcp is not None)
            and (
                not self.cfg.simulated
                or (
                    self.node.get_clock().ros_time_is_active
                    and self.clock_at is not None
                    and now - self.clock_at <= MAX_AGE
                )
            )
        )

    def move(self, q, duration):
        from control_msgs.action import FollowJointTrajectory
        from rclpy.duration import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.cfg.joints
        for pos, seconds in [(self.joints.pos, 0), (q, duration)]:
            point = JointTrajectoryPoint()
            point.positions = pos
            point.velocities = [0.0] * len(pos)
            point.time_from_start = Duration(seconds=seconds).to_msg()
            goal.trajectory.points.append(point)
        self.handle = self.status = None
        self.stopping = False
        self.pending = self.client.send_goal_async(goal)

    def cancel(self):
        # A stop may arrive before the action server accepts the goal.
        if not self.stopping and self.handle is not None and self.handle.accepted:
            self.handle.cancel_goal_async()
        self.stopping = True

    def twist(self, linear, angular):
        from geometry_msgs.msg import Twist

        msg = Twist()
        msg.linear.x, msg.angular.z = linear, angular
        self.pub.publish(msg)

    def close(self):
        import rclpy

        self.node.destroy_node()
        rclpy.try_shutdown()


class MockBackend:
    """Local cubic joint motion with finite braking and planar odometry."""

    def __init__(self, cfg):
        pos = [min(hi, max(lo, 0.0)) for lo, hi in cfg.limits]
        self.joints = Joints(0, pos, [0.0] * len(pos))
        self.base = Base(0, 0, 0, 0, 0, 0) if cfg.drive else None
        self.tcp = self.status = self.path = None
        self.speed = self.command = ZERO

    def ready(self, now):
        return True

    def move(self, q, duration):
        self.path = self.joints, q, duration
        self.status = None

    def cancel(self):
        self.path = None
        self.status = "canceled"

    def twist(self, linear, angular):
        self.command = linear, angular

    def poll(self, now):
        j = self.joints
        dt = now - j.stamp
        if self.path:
            start, q, duration = self.path
            u = min(1, (now - start.stamp) / duration)
            delta = [b - a for a, b in zip(start.pos, q)]
            pos = [a + d * u * u * (3 - 2 * u) for a, d in zip(start.pos, delta)]
            vel = [d * 6 * u * (1 - u) / duration for d in delta]
            if u == 1:
                self.path = None
                self.status = "succeeded"
        else:
            vel = [v * max(0, 1 - dt * 40) for v in j.vel]
            pos = [x + v * dt for x, v in zip(j.pos, vel)]
        self.joints = Joints(now, pos, vel)
        if self.base:
            b = self.base
            self.speed = tuple(
                old + max(-dt, min(dt, new - old)) for old, new in zip(self.speed, self.command)
            )
            v, w = self.speed
            self.base = Base(
                now,
                b.x + v * dt * math.cos(b.yaw),
                b.y + v * dt * math.sin(b.yaw),
                b.yaw + w * dt,
                abs(v),
                abs(w),
            )

    def close(self):
        pass


class Bridge:
    def __init__(self, cfg, backend, clock=time.monotonic, sleep=time.sleep):
        self.cfg, self.io = cfg, backend
        self.clock, self.sleep = clock, sleep
        self.goals = {}
        self.active = self.fault = None
        self.brake_until = 0
        self.last_rx = clock()

    def in_limits(self, q):
        return vector(q, len(self.cfg.joints)) and all(
            lo <= x <= hi for x, (lo, hi) in zip(q, self.cfg.limits)
        )

    def ready(self, now):
        samples = [self.io.joints]
        if self.cfg.drive:
            samples.append(self.io.base)
        return (
            all(s is not None and now - s.stamp <= MAX_AGE for s in samples)
            and self.in_limits(self.io.joints.pos)
            and self.io.ready(now)
        )

    def hello(self):
        q = self.io.joints.pos.copy()
        lo, hi = self.cfg.limits[0]
        q[0] += min(0.1, hi - q[0]) if hi - q[0] >= q[0] - lo else -min(0.1, q[0] - lo)
        probe = {"start": {"command": "move_j", "args": {"q": q}}}
        if self.cfg.tf:
            probe["hold_pos"] = "/tcp/pos"
        elif len(q) == 3:
            probe["hold_pos"] = "/joints/pos"
        commands = [{"name": "move_j", "resumable": True}]
        if self.cfg.drive:
            commands.append({"name": "drive", "resumable": False, "result_key": "base"})
            probe["conflict"] = {"command": "drive", "args": {"forward_m": 0.08, "turn_rad": 0}}
            probe["brakes"] = True
        else:
            probe["conflict"] = probe["start"]
        caps = {"commands": commands, "observations": ["state"], "probe": probe}
        if self.cfg.simulated:
            caps["simulated"] = True
        return {
            "op": "hello",
            "version": 1,
            "driver": "ros2",
            "capabilities": caps,
            "deadman_ms": self.cfg.deadman_ms,
        }

    def state(self):
        j = self.io.joints
        data = {"joints": {"names": self.cfg.joints, "pos": j.pos, "vel": j.vel}}
        if self.io.base:
            data["base"] = {"xy_yaw": self.io.base.pose()}
        if self.io.tcp:
            data["tcp"] = self.io.tcp
        return data

    def trip(self, reason):
        if self.fault is None:
            self.fault = reason
            if self.active:
                self.goals[self.active].update(status="aborted", message=reason)
        try:
            if self.active and self.arm:
                self.io.cancel()
        finally:
            if self.cfg.drive:
                self.io.twist(*ZERO)

    def finish(self, status, **fields):
        self.goals[self.active].update(status=status, **fields)
        self.active = None

    def start(self, command, args, now):
        if self.active or now < self.brake_until:
            return {"error": "busy or braking"}
        if not self.io.joints.still() or (self.io.base and not self.io.base.still()):
            return {"error": "robot not stationary"}
        if not isinstance(args, dict):
            return {"error": "expected args object"}
        if command == "move_j":
            if set(args) != {"q"} or not self.in_limits(args["q"]):
                return {"error": "invalid joint target or outside limits"}
            self.q = list(map(float, args["q"]))
            distance = max(abs(a - b) for a, b in zip(self.q, self.io.joints.pos))
            # Cubic with zero endpoint velocities. Keep repeated probes interruptible.
            duration = max(
                1 + self.cfg.deadman_ms / 1000,
                1.5 * distance / self.cfg.joint_speed,
                math.sqrt(6 * distance / self.cfg.joint_accel),
            )
            if duration > 3600:
                return {"error": "trajectory too long"}
            self.deadline = now + duration + 2
        elif command == "drive" and self.cfg.drive:
            if set(args) != {"forward_m", "turn_rad"} or not vector(list(args.values()), 2):
                return {"error": "expected finite forward_m and turn_rad"}
            f, t = args["forward_m"], args["turn_rad"]
            if abs(f) > 0.5 or abs(t) > math.pi / 2 or not (f or t):
                return {"error": "invalid drive distance or angle"}
            self.legs = [(True, t), (False, f)] if t and f else [(bool(t), t or f)]
            self.origin = self.io.base
            self.deadline = now + 3 + 3 * (abs(t) / 0.3 + abs(f) / 0.1)
            self.segment_end = now + SEGMENT
        else:
            return {"error": "unsupported command"}

        gid = str(len(self.goals) + 1)
        self.active = gid
        self.goals[gid] = {"status": "executing"}
        self.arm = command == "move_j"
        self.canceling = False
        self.stopped_at = None
        if self.arm:
            self.io.move(self.q, duration)
        else:
            self.drive(now)
        return {"goal_id": gid}

    def trajectory(self, now):
        status = self.io.status
        if status is None:
            return
        if self.canceling and status not in ("canceled", "aborted"):
            self.trip("trajectory cancellation not confirmed")
            return
        j = self.io.joints
        if self.stopped_at is None:
            self.stopped_at = max(now, j.stamp)
        if j.stamp <= self.stopped_at or not j.still():
            return
        if self.canceling:
            self.finish("canceled", message=f"trajectory {status}, joints stationary")
        elif status == "succeeded" and all(abs(x - y) <= 0.005 for x, y in zip(j.pos, self.q)):
            self.finish("succeeded")
        else:
            self.finish("aborted", message=f"trajectory {status} without confirmed arrival")

    def drive(self, now):
        b = self.io.base
        turning, target = self.legs[0]
        remaining = target - b.displacement(self.origin, turning)
        limit, tolerance = (0.3, 0.015) if turning else (0.1, 0.005)
        if (
            self.canceling
            or now >= self.segment_end
            or remaining * target <= 0
            or abs(remaining) <= tolerance
        ):
            if self.stopped_at is None:
                self.stopped_at = max(now, b.stamp)
        if self.stopped_at is None:
            speed = max(-limit, min(limit, 5 * remaining))
            linear, angular = (0.0, speed) if turning else (speed, 0.0)
            self.io.twist(linear, angular)
            return

        self.io.twist(*ZERO)
        if b.stamp <= self.stopped_at or not b.still():
            return
        if self.canceling:
            self.brake_until = now + BRAKE_WINDOW
            self.finish("canceled")
            return
        if remaining * target < 0 and abs(remaining) > tolerance:
            self.trip("drive overshoot")
            return
        if abs(remaining) <= tolerance:
            self.legs.pop(0)
            if not self.legs:
                self.brake_until = now + BRAKE_WINDOW
                self.finish("succeeded", result={"xy_yaw": b.pose()})
                return
            self.origin = b
        self.segment_end = now + SEGMENT
        self.stopped_at = None

    def watchdog(self):
        if not self.fault and self.clock() - self.last_rx >= self.cfg.deadman_ms / 1000:
            self.trip("deadman timeout")

    def tick(self):
        self.watchdog()
        self.io.poll(self.clock())
        self.watchdog()
        now = self.clock()
        if self.fault:
            if self.cfg.drive:
                self.io.twist(*ZERO)
            return
        if not self.ready(now):
            self.trip("ROS unavailable or invalid/stale feedback")
            return
        if self.active is None:
            if now < self.brake_until:
                self.io.twist(*ZERO)
            return
        if now >= self.deadline or (self.stopped_at is not None and now - self.stopped_at >= STOP_TIMEOUT):
            self.trip("motion or stop confirmation timed out")
        elif self.arm:
            self.trajectory(now)
        else:
            self.drive(now)

    def cancel(self):
        self.canceling = True
        self.deadline = self.clock() + STOP_TIMEOUT
        if self.arm:
            self.io.cancel()
        else:
            self.io.twist(*ZERO)
            self.stopped_at = self.clock()
        while self.active and not self.fault:
            self.sleep(POLL)
            self.tick()

    def handle(self, req):
        op, gid = req.get("op"), req.get("goal_id")
        # Stop before the next control tick could publish another nonzero Twist.
        if op == "cancel" and self.active and gid == self.active:
            self.watchdog()
            if not self.fault:
                self.last_rx = self.clock()
                self.cancel()
        else:
            self.tick()
        if op in ("goal", "cancel") and (not isinstance(gid, str) or gid not in self.goals):
            return {"error": "unknown goal"}
        if self.fault and op != "goal":
            return {"error": self.fault, "fault": "fatal"}
        if op in ("goal", "cancel"):
            reply = self.goals[gid]
        elif op == "alive":
            reply = {"ok": True}
        elif op == "observe" and req.get("what") == "state" and req.get("args") == {}:
            reply = {"data": self.state()}
        elif op == "start":
            reply = self.start(req.get("command"), req.get("args"), self.clock())
        else:
            return {"error": "unsupported request"}
        if "error" not in reply and op != "cancel":
            self.last_rx = self.clock()
        return reply

    def shutdown(self):
        try:
            self.trip("stdin EOF")
            end = self.clock() + STOP_TIMEOUT
            while self.active and self.clock() < end:
                self.sleep(POLL)
                self.tick()
                if self.arm:
                    if self.io.status not in ("canceled", "aborted", "rejected"):
                        continue
                    sample = self.io.joints
                else:
                    sample = self.io.base
                if sample and sample.still() and sample.stamp > end - STOP_TIMEOUT:
                    break
            else:
                if self.active:
                    print("stop unconfirmed at shutdown", file=sys.stderr)
        finally:
            self.io.close()


def respond(driver, line):
    try:
        req = json.loads(line)
    except (ValueError, RecursionError):
        return {"error": "invalid json"}
    rid = req.get("id") if isinstance(req, dict) else None
    if type(rid) is not int or not 0 < rid < 2**64:
        return {"error": "missing integer id"}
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
    output = os.dup(1)
    os.dup2(2, 1)  # Keep native middleware diagnostics off the protocol pipe.
    backend = MockBackend(cfg) if cfg.mock else RosBackend(cfg)
    driver = Bridge(cfg, backend)
    try:
        deadline = time.monotonic() + 10
        while True:
            now = time.monotonic()
            backend.poll(now)
            if driver.ready(now):
                break
            if now >= deadline:
                raise RuntimeError("ROS startup timed out: check action, feedback, limits and clock")
            time.sleep(POLL)
        serve(driver, output)
    finally:
        driver.shutdown()
        os.close(output)


if __name__ == "__main__":
    main()
