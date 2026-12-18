"""Deterministic motion and transport tests without a ROS installation."""

import io
import math
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from tools.drivers import ros2_driver as ros


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.configure("--drive")

    def configure(self, *flags):
        self.now = 10.0
        cfg = ros.options(["--mock", *flags])
        self.io = ros.MockBackend(cfg)
        self.driver = ros.Bridge(cfg, self.io, lambda: self.now, self.sleep)
        self.driver.tick()

    def sleep(self, dt):
        self.now += dt

    def advance(self, seconds):
        for i in range(round(seconds / ros.POLL)):
            self.sleep(ros.POLL)
            self.driver.tick()
            if i % 50 == 0:
                self.assertEqual(self.request("alive"), {"ok": True})

    def request(self, op, **kw):
        return self.driver.handle({"op": op, **kw})

    def start(self, command="move_j", **args):
        return self.request("start", command=command, args=args)

    def state(self):
        return self.request("observe", what="state", args={})["data"]

    def move(self):
        return self.start(q=[0.2, -0.1, 0])["goal_id"]

    def drive(self, f=0.3, t=0):
        return self.start("drive", forward_m=f, turn_rad=t)["goal_id"]

    def cancel(self, gid):
        return self.request("cancel", goal_id=gid)

    def goal(self, gid):
        return self.request("goal", goal_id=gid)["status"]

    def assert_locked(self, gid):
        self.assertEqual(self.goal(gid), "aborted")
        for op in ("alive", "start", "recover", "cancel", "alive"):
            self.assertEqual(self.request(op, goal_id=gid)["fault"], "fatal")

    def test_handshake_and_explicit_simulation(self):
        caps = self.driver.hello()["capabilities"]
        self.assertNotIn("simulated", caps)
        self.assertTrue(caps["probe"]["brakes"])
        self.assertEqual(caps["probe"]["hold_pos"], "/joints/pos")
        self.configure("--simulated", "--joints", "a,b")
        caps = self.driver.hello()["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertEqual(caps["commands"], [{"name": "move_j", "resumable": True}])
        self.assertNotIn("hold_pos", caps["probe"])
        self.assertEqual(self.state()["joints"]["names"], ["a", "b"])
        self.assertNotIn("base", self.state())
        self.assertIn("error", self.start("drive", forward_m=0.1, turn_rad=0))

    def test_joint_limits_and_cubic_profile(self):
        self.configure(
            "--joint-speed", "0.1", "--joint-accel", "0.1", "--limits", "[[-1,0.2],[-0.1,1],[-1,1]]"
        )
        self.assertIn("error", self.start(q=[0.21, 0, 0]))
        gid = self.move()
        duration = self.io.path[-1]
        self.assertLessEqual(1.5 * 0.2 / duration, 0.1)
        self.assertLessEqual(6 * 0.2 / duration**2, 0.1)
        self.advance(duration / 2)
        joints = self.state()["joints"]
        self.assertAlmostEqual(joints["pos"][0], 0.1, delta=0.001)
        self.assertGreater(joints["vel"][0], 0)
        self.assertLess(joints["vel"][1], 0)
        self.advance(duration / 2 + 0.05)
        self.assertEqual(self.goal(gid), "succeeded")
        self.assertEqual(self.state()["joints"]["pos"], [0.2, -0.1, 0])

    def test_cancel_needs_terminal_result_and_new_still_feedback(self):
        for status in ("canceled", "aborted"):
            self.configure()
            gid = self.move()
            self.advance(0.55)
            before = self.now
            poll = self.io.poll

            def delayed(now):
                poll(now)
                self.io.status = status if now - before >= 0.2 else None

            with patch.object(self.io, "poll", delayed):
                self.assertEqual(self.cancel(gid)["status"], "canceled")
            self.assertGreater(self.now - before, 0.2)
            self.assertTrue(self.io.joints.still())
            pos = self.io.joints.pos
            self.advance(0.4)
            self.assertAlmostEqual(pos[0], self.io.joints.pos[0], delta=0.0002)

    def test_cancel_times_out_or_wrong_result_latches(self):
        for status in (None, "succeeded", "rejected", "failed"):
            self.configure()
            gid = self.move()
            with patch.object(self.io, "cancel", lambda: setattr(self.io, "status", status)):
                self.assertIn("error", self.cancel(gid))
            self.assert_locked(gid)

    def test_cancel_rejects_moving_arm_or_base(self):
        for arm in (True, False):
            self.configure("--drive")
            gid = self.move() if arm else self.drive()
            self.advance(0.2)
            poll = self.io.poll

            def stuck(now):
                poll(now)
                if arm:
                    self.io.joints.vel[-1] = -0.05
                else:
                    self.io.base.angular = 0.01

            with patch.object(self.io, "poll", stuck):
                self.assertIn("timed out", self.cancel(gid)["error"])
            self.assert_locked(gid)
            self.assertEqual(self.io.command, ros.ZERO)

    def test_stale_zero_velocity_cannot_confirm_stop(self):
        for arm in (True, False):
            self.configure("--drive")
            gid = self.move() if arm else self.drive()
            with patch.object(self.io, "poll", lambda now: None):
                self.assertIn("stale", self.cancel(gid)["error"])
            self.assert_locked(gid)

    def test_turn_then_reverse_brakes_between_segments_and_at_end(self):
        with patch.object(self.io, "twist", wraps=self.io.twist) as send:
            gid = self.drive(-0.18, 0.4)
            self.advance(6)
        self.assertEqual(self.goal(gid), "succeeded")
        x, y, yaw = self.state()["base"]["xy_yaw"]
        self.assertAlmostEqual(yaw, 0.4, delta=0.015)
        self.assertAlmostEqual(x, -0.18 * math.cos(yaw), delta=0.005)
        self.assertAlmostEqual(y, -0.18 * math.sin(yaw), delta=0.005)
        self.assertTrue(self.io.base.still())
        self.assertEqual(self.io.command, ros.ZERO)
        self.assertGreater(sum(c.args == ros.ZERO for c in send.call_args_list), 5)
        self.assertTrue(all(not (v and w) for v, w in (c.args for c in send.call_args_list)))

    def test_stuck_odometry_aborts_instead_of_reporting_distance(self):
        gid = self.drive(0.03)
        poll = self.io.poll

        def blocked(now):
            poll(now)
            self.io.base.x = 0

        with patch.object(self.io, "poll", blocked):
            for _ in range(50):
                self.sleep(0.1)
                self.request("alive")
        self.assert_locked(gid)
        self.assertEqual(self.io.command, ros.ZERO)

    def test_conflicts_during_motion_and_after_confirmed_brake(self):
        old = self.move()
        self.assertIn("error", self.start("drive", forward_m=0.1, turn_rad=0))
        self.cancel(old)
        gid = self.drive()
        self.advance(0.2)
        self.assertIn("error", self.cancel("unknown"))
        self.assertEqual(self.cancel(old)["status"], "canceled")
        self.assertEqual(self.goal(gid), "executing")
        self.assertGreater(self.io.command[0], 0)
        with patch.object(self.io, "twist", wraps=self.io.twist) as send:
            self.assertEqual(self.cancel(gid)["status"], "canceled")
            self.assertGreater(send.call_count, 2)
            self.assertTrue(all(c.args == ros.ZERO for c in send.call_args_list))
        self.assertTrue(self.io.base.still())
        self.assertIn("error", self.start(q=[0] * 3))
        self.assertIn("error", self.start("drive", forward_m=0.1, turn_rad=0))
        self.advance(ros.BRAKE_WINDOW + 0.01)
        self.move()

    def test_deadman_and_eof_stop_arm_and_base(self):
        for arm in (True, False):
            for eof in (True, False):
                self.configure("--drive")
                gid = self.move() if arm else self.drive()
                self.advance(0.2)
                if eof:
                    self.driver.shutdown()
                else:
                    self.sleep(1.01)
                    self.assertIn("deadman", self.request("alive")["error"])
                    self.sleep(0.4)
                    self.driver.tick()
                self.assertIsNone(self.io.path)
                self.assertEqual(self.io.command, ros.ZERO)
                self.assertTrue(self.io.joints.still())
                self.assertTrue(self.io.base.still())
                self.assert_locked(gid)

    def test_invalid_requests_do_not_feed_deadman(self):
        gid = self.move()
        self.sleep(0.6)
        for line in (b'{"id":', b"{}", b'{"id":true}', b"\xff", b"null"):
            self.assertNotIn("id", ros.respond(self.driver, line))
        self.assertEqual(ros.respond(self.driver, b'{"op":"bad","id":3}')["id"], 3)
        self.sleep(0.5)
        self.assert_locked(gid)

    def test_invalid_arguments_do_not_move(self):
        for q in ([1, 2], [True, 0, 0], [4, 0, 0], [0, math.nan, 0], [math.inf] * 3, "abc", None):
            self.assertIn("error", self.start(q=q))
        for f, t in ((True, 0), (0, 0), (0.51, 0), (0, -2), (math.nan, 0), (0, "1")):
            self.assertIn("error", self.start("drive", forward_m=f, turn_rad=t))
        self.assertIn("error", self.start(q=[0] * 3, extra=2))
        self.assertIn("error", self.start("drive", forward_m=0.1))
        self.assertIn("error", self.start("grip"))
        self.assertIn("error", self.request("observe", what="find"))
        self.assertIn("error", self.request("goal", goal_id=[]))
        self.assertIsNone(self.driver.active)
        self.assertIsNone(self.io.path)
        self.assertEqual(self.io.command, ros.ZERO)

    def test_invalid_flags(self):
        for args in (
            ["--joints", "a,a"],
            ["--joints", "a,"],
            ["--deadman-ms", "99"],
            ["--deadman-ms", "10001"],
            ["--joint-speed", "nan"],
            ["--joint-accel", "0"],
            ["--limits", "[[0,1]]"],
            ["--limits", "[[0,1],[2,1],[0,1]]"],
        ):
            with self.assertRaises(SystemExit), patch.object(sys, "stderr", io.StringIO()):
                ros.options(args)


class AdapterTest(unittest.TestCase):
    def test_joint_feedback_is_ordered_and_requires_measured_velocities(self):
        msg = SimpleNamespace(name=["b", "a", "other"], position=[2, 1, 0], velocity=[0, -1, 0])
        sample = ros.joint_sample(msg, ["a", "b"], 1)
        self.assertEqual(sample.pos, [1, 2])
        self.assertEqual(sample.vel, [-1, 0])
        for msg.velocity in ([], [0], [math.nan, 0, 0]):
            with self.assertRaises(ValueError):
                ros.joint_sample(msg, ["a", "b"], 1)

    def test_simulation_requires_a_live_ros_clock(self):
        backend = ros.RosBackend.__new__(ros.RosBackend)
        backend.node = Mock()
        backend.cfg = ros.options(["--simulated"])
        backend.client = Mock()
        backend.clock_at = None
        clock = backend.node.get_clock.return_value
        clock.ros_time_is_active = True
        self.assertFalse(backend.ready(2))
        backend.clock_at = 2
        self.assertTrue(backend.ready(2))
        self.assertFalse(backend.ready(2.5))
        clock.ros_time_is_active = False
        self.assertFalse(backend.ready(2))

    def test_replayed_and_stale_feedback_cannot_confirm_a_stop(self):
        backend = ros.RosBackend.__new__(ros.RosBackend)
        backend.node = Mock()
        backend.last_stamp = {}
        backend.node.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        msg = Mock()
        msg.header.stamp.sec, msg.header.stamp.nanosec = 2, 0
        backend.stamp(msg, "joints")
        backend.stamp(msg, "odom")
        with self.assertRaises(ValueError):
            backend.stamp(msg, "joints")
        msg.header.stamp.sec = 1
        with self.assertRaises(ValueError):
            backend.stamp(msg)

    def test_trajectory_uses_configured_order_and_zero_endpoint_velocities(self):
        backend = ros.RosBackend.__new__(ros.RosBackend)
        backend.cfg = ros.options(["--joints", "b,a"])
        backend.client = Mock()
        backend.joints = ros.Joints(1, [0.0, 0.1], [0.0, 0.0])
        trajectory = SimpleNamespace(points=[])
        action = Mock()
        action.FollowJointTrajectory.Goal.return_value.trajectory = trajectory
        modules = {
            "control_msgs.action": action,
            "rclpy.duration": Mock(Duration=lambda seconds: SimpleNamespace(to_msg=lambda: seconds)),
            "trajectory_msgs.msg": Mock(JointTrajectoryPoint=SimpleNamespace),
        }
        with patch.dict(sys.modules, modules):
            backend.move([0.2, 0.3], 2.0)
        backend.client.send_goal_async.assert_called_once_with(action.FollowJointTrajectory.Goal.return_value)
        self.assertEqual(trajectory.joint_names, ["b", "a"])
        self.assertEqual([p.positions for p in trajectory.points], [[0.0, 0.1], [0.2, 0.3]])
        self.assertEqual([p.time_from_start for p in trajectory.points], [0, 2.0])
        self.assertTrue(all(p.velocities == [0, 0] for p in trajectory.points))

    def test_cancel_before_goal_acceptance_uses_the_returned_handle(self):
        io = ros.RosBackend.__new__(ros.RosBackend)
        io.node, io.pending = Mock(), Mock()
        io.node.get_clock.return_value.now.return_value.nanoseconds = 1
        io.cfg = ros.options([])
        io.handle = io.result = None
        io.last_clock = 0
        io.stopping = False
        io.cancel()
        handle = io.pending.result.return_value
        handle.accepted = True
        handle.get_result_async.return_value.done.return_value = False
        with patch.dict(sys.modules, {"rclpy": Mock()}):
            io.poll(1)
            io.poll(2)
        handle.cancel_goal_async.assert_called_once_with()
        handle.get_result_async.assert_called_once_with()
