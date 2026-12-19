"""Deterministic tests of the simulated SO-101 driver."""

import io
import json
import math
import sys
import unittest
from unittest.mock import patch

from tools.drivers import so101_driver as so


class DriverTest(unittest.TestCase):
    def setUp(self):
        self.configure()

    def configure(self, *flags):
        self.now = 10.0
        cfg = so.options(["--mock", "--simulated", *flags])
        self.bus = so.MockBus(cfg)
        self.driver = so.Driver(cfg, self.bus, lambda: self.now, self.sleep)

    def sleep(self, dt):
        self.now += dt

    def advance(self, seconds):
        for i in range(round(seconds / so.POLL)):
            self.sleep(so.POLL)
            self.driver.tick()
            if i % 20 == 0:
                self.request("alive")

    def request(self, op, **kw):
        reply = so.respond(self.driver, json.dumps({"id": 7, "op": op, **kw}))
        self.assertEqual(reply.pop("id"), 7)
        return reply

    def start(self, command="move_j", **args):
        return self.request("start", command=command, args=args)

    def state(self):
        return self.request("observe", what="state", args={})["data"]

    def move(self, q=(0.3, -0.2, 0.25, 0.1, -0.4)):
        return self.start(q=list(q))["goal_id"]

    def goal(self, gid):
        return self.request("goal", goal_id=gid)["status"]

    def assert_locked(self, gid, fault="fatal"):
        self.assertEqual(self.goal(gid), "aborted")
        for op in ("alive", "start", "recover", "alive"):
            self.assertEqual(self.request(op, command="move_j", args={"q": [0] * 5})["fault"], fault)

    def test_handshake_declares_simulation_and_a_reachable_probe(self):
        hello = self.driver.hello()
        caps = hello["capabilities"]
        self.assertEqual((hello["version"], hello["driver"], hello["deadman_ms"]), (1, "so101", 500))
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual(
            caps["commands"],
            [
                {"name": "move_j", "resumable": True},
                {"name": "grip", "resumable": False, "result_key": "gripper"},
            ],
        )
        probe = caps["probe"]
        self.assertEqual(probe["hold_pos"], "/tcp/pos")
        self.assertEqual(probe["conflict"], probe["start"])
        q = probe["start"]["args"]["q"]
        self.assertEqual(q, [0.1, 0, 0, 0, 0])
        self.assertIn("goal_id", self.start(q=q))
        state = self.state()
        self.assertEqual(state["joints"]["names"], so.ARM)
        self.assertEqual(len(state["tcp"]["pos"]), 3)
        self.assertEqual(set(state["gripper"]), {"pos", "load"})

    def test_probe_stays_inside_a_narrow_first_joint_range(self):
        self.configure("--limits", "[[0.05,0.12],[-1,1],[-1,1],[-1,1],[-1,1],[0,1]]")
        q = self.driver.hello()["capabilities"]["probe"]["start"]["args"]["q"]
        self.assertEqual(q[0], 0.12)
        self.assertIn("goal_id", self.start(q=q))

    def test_forward_kinematics_follows_the_urdf_chain(self):
        x, y, z = so.tcp([0] * 5)
        self.assertAlmostEqual(x, 0.3914, delta=0.001)
        self.assertAlmostEqual(y, 0, delta=0.001)
        self.assertAlmostEqual(z, 0.2265, delta=0.001)
        # The pan axis is vertical through the base joint origin.
        axis = so.CHAIN[0][0]
        for pan in (-1, 0.5):
            px, py, pz = so.tcp([pan, 0, 0, 0, 0])
            self.assertAlmostEqual(pz, z, delta=1e-4)
            self.assertAlmostEqual(math.hypot(px - axis[0], py - axis[1]), x - axis[0], delta=1e-4)
        # Wrist roll turns the gripper about its own axis only slightly off the TCP.
        self.assertLess(math.dist(so.tcp([0, 0, 0, 0, 1]), (x, y, z)), 0.01)
        self.assertGreater(math.dist(so.tcp([0, 0.3, 0, 0, 0]), (x, y, z)), 0.05)

    def test_invalid_arguments_and_limits_do_not_move(self):
        lo, hi = so.URDF_LIMITS[2]
        for q in (
            [0] * 4,
            [0] * 6,
            [True, 0, 0, 0, 0],
            [0, math.nan, 0, 0, 0],
            [math.inf] * 5,
            [0, 0, hi + 0.001, 0, 0],
            [0, 0, lo - 0.001, 0, 0],
            "abc",
            None,
        ):
            self.assertIn("error", self.start(q=q))
        self.assertIn("error", self.start(q=[0] * 5, speed=1))
        self.assertIn("error", self.request("start", command="move_j", args=[0] * 5))
        for action in ("half", None, 1):
            self.assertIn("error", self.start("grip", action=action))
        self.assertIn("error", self.start("grip", action="open", force=1))
        for command in ("move_ee", "drive", None):
            self.assertIn("error", self.start(command))
        self.assertIn("error", self.request("observe", what="image", args={}))
        self.assertIn("error", self.request("goal", goal_id=[]))
        self.assertIn("error", self.request("cancel", goal_id="1"))
        self.assertIn("error", self.request("teleport"))
        self.assertIsNone(self.driver.active)
        self.assertEqual(self.bus.goal, [0.0] * 6)

    def test_synchronized_trapezoid_respects_speed_and_acceleration(self):
        self.configure("--joint-speed", "0.4", "--joint-accel", "1.0")
        q = [0.6, -0.3, 0.45, 0.0, -0.15]
        gid = self.move(q)
        dt, prev, peak_v, peak_a, path = 0.01, [0.0] * 6, 0.0, 0.0, []
        for _ in range(int(2.5 / dt)):
            self.advance(dt)
            vel = self.bus.vel
            peak_v = max(peak_v, *map(abs, vel))
            peak_a = max(peak_a, *(abs(a - b) / dt for a, b in zip(vel, prev)))
            prev = vel.copy()
            path.append(self.bus.pos[:5])
        self.assertEqual(self.goal(gid), "succeeded")
        self.assertLessEqual(peak_v, 0.4 + 1e-9)
        self.assertLessEqual(peak_a, 1.0 + 1e-6)
        self.assertEqual(self.state()["joints"]["pos"], q)
        self.assertTrue(self.driver.still())
        # Every joint covers the same fraction of its travel, so they arrive together.
        for pos in path[::20]:
            fractions = [p / t for p, t in zip(pos, q) if t]
            self.assertLess(max(fractions) - min(fractions), 0.06)

    def test_moves_wait_for_the_deadman_interval_at_least(self):
        gid = self.start(q=[0.01, 0, 0, 0, 0])["goal_id"]
        self.advance(1.2)
        self.assertEqual(self.goal(gid), "executing")
        self.advance(0.6)
        self.assertEqual(self.goal(gid), "succeeded")

    def test_cancel_brakes_and_confirms_a_held_stop(self):
        gid = self.move()
        self.advance(0.6)
        moving = max(map(abs, self.bus.vel))
        self.assertGreater(moving, 0.1)
        before = self.now
        self.assertEqual(self.request("cancel", goal_id=gid)["status"], "canceled")
        self.assertGreater(self.now - before, so.SETTLE)
        self.assertTrue(self.driver.still())
        self.assertTrue(self.driver.holding())
        tcp = self.state()["tcp"]["pos"]
        self.advance(1.0)
        self.assertLess(math.dist(tcp, self.state()["tcp"]["pos"]), 1e-9)
        self.assertEqual(self.request("cancel", goal_id=gid)["status"], "canceled")
        self.assertEqual(self.request("alive"), {"ok": True})
        self.assertIn("goal_id", self.start(q=[0] * 5))

    def test_cancel_of_an_old_goal_leaves_the_active_goal_running(self):
        old = self.move()
        self.request("cancel", goal_id=old)
        gid = self.move([0.2] * 5)
        self.advance(0.2)
        self.assertEqual(self.request("cancel", goal_id=old)["status"], "canceled")
        self.assertEqual(self.goal(gid), "executing")
        self.assertIn("error", self.request("cancel", goal_id="missing"))
        self.assertEqual(self.goal(gid), "executing")

    def test_unconfirmed_stop_latches_a_fatal_fault(self):
        gid = self.move()
        self.advance(0.5)
        step = self.bus.step

        def runaway(dt):
            step(dt)
            self.bus.vel[3] = 0.05

        with patch.object(self.bus, "step", runaway):
            reply = self.request("cancel", goal_id=gid)
        self.assertEqual(reply, {"error": "stop not confirmed", "fault": "fatal"})
        self.assert_locked(gid)

    def test_busy_arm_refuses_new_motion_and_grip(self):
        gid = self.move()
        self.advance(0.1)
        self.assertIn("busy", self.start(q=[0] * 5)["error"])
        self.assertIn("busy", self.start("grip", action="close")["error"])
        self.request("cancel", goal_id=gid)
        grip = self.start("grip", action="close")["goal_id"]
        self.assertIn("busy", self.start(q=[0] * 5)["error"])
        self.assertEqual(self.request("cancel", goal_id=grip)["status"], "canceled")

    def test_grip_reports_measured_opening_and_holding(self):
        lo, hi = so.URDF_LIMITS[so.GRIPPER]
        gid = self.start("grip", action="open")["goal_id"]
        self.advance(4)
        reply = self.request("goal", goal_id=gid)
        self.assertEqual(reply["status"], "succeeded")
        self.assertEqual(reply["result"]["pos"], hi)
        self.assertFalse(reply["result"]["holding"])
        self.assertEqual(self.state()["gripper"]["pos"], hi)

        self.bus.jaw_stop = 0.6
        gid = self.start("grip", action="close")["goal_id"]
        self.advance(4)
        result = self.request("goal", goal_id=gid)["result"]
        self.assertEqual(result["pos"], 0.6)
        self.assertGreaterEqual(result["load"], so.STALL_LOAD)
        self.assertTrue(result["holding"])

        self.bus.jaw_stop = None
        gid = self.start("grip", action="close")["goal_id"]
        self.advance(4)
        result = self.request("goal", goal_id=gid)["result"]
        self.assertEqual((result["pos"], result["holding"]), (lo, False))

    def test_deadman_and_eof_stop_and_latch(self):
        for eof in (False, True):
            self.configure()
            gid = self.move()
            self.advance(0.5)
            if eof:
                self.driver.shutdown()
            else:
                self.sleep(0.51)
                self.assertIn("deadman", self.request("alive")["error"])
                self.advance(0.3)
            self.assertTrue(self.driver.stopped)
            self.assertTrue(self.driver.still())
            pos = self.bus.pos.copy()
            self.sleep(1)
            self.driver.tick()
            self.assertEqual(self.bus.pos, pos)
            self.assert_locked(gid)
            self.assertIn("error", self.request("cancel", goal_id=gid))

    def test_invalid_requests_do_not_feed_the_deadman(self):
        gid = self.move()
        self.sleep(0.3)
        for line in (b'{"id":', b"{}", b'{"id":true}', b'{"id":0}', b"\xff", b"null"):
            self.assertNotIn("id", so.respond(self.driver, line))
        self.assertEqual(so.respond(self.driver, b'{"op":"bad","id":3}')["id"], 3)
        self.sleep(0.3)
        self.assertEqual(so.respond(self.driver, b'{"op":"alive","id":4}')["id"], 4)
        self.sleep(0.45)
        self.driver.tick()
        self.assertEqual(self.driver.goals[gid]["status"], "executing")
        self.sleep(0.1)
        self.driver.tick()
        self.assert_locked(gid)

    def test_overload_is_recoverable_after_a_confirmed_stop(self):
        gid = self.move()
        self.advance(0.5)
        self.bus.external[2] = 1.0
        self.advance(0.05)
        reply = self.request("alive")
        self.assertEqual(reply["fault"], "recoverable")
        self.assertIn("elbow_flex", reply["error"])
        self.assertEqual(self.request("cancel", goal_id=gid)["status"], "aborted")
        self.assertTrue(self.driver.stopped)
        self.assertEqual(self.start(q=[0] * 5)["fault"], "recoverable")
        # Heartbeats keep the deadman fed while a person decides.
        self.advance(2)
        self.assertEqual(self.request("recover")["fault"], "recoverable")
        self.assertFalse(self.bus.torque[2])
        self.bus.external[2] = 0.0
        self.advance(0.1)
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertTrue(all(self.bus.torque))
        self.assertEqual(self.request("alive"), {"ok": True})
        gid = self.move([0] * 5)
        self.advance(3)
        self.assertEqual(self.goal(gid), "succeeded")

    def test_brief_link_loss_is_recoverable_and_long_loss_is_fatal(self):
        for outage, fault in ((0.05, "recoverable"), (1.0, "fatal")):
            self.configure()
            gid = self.move()
            self.advance(0.5)
            self.bus.link_down = True
            self.advance(outage)
            self.bus.link_down = False
            self.advance(0.3)
            self.assertEqual(self.request("alive")["fault"], fault)
            self.assertEqual(self.goal(gid), "aborted")
            self.assertTrue(self.driver.still())
            if fault == "recoverable":
                self.assertTrue(self.driver.holding())
                self.assertEqual(self.request("recover"), {"ok": True})
                self.assertEqual(self.request("alive"), {"ok": True})
            else:
                self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_invalid_flags(self):
        for args in (
            [],
            ["--mock"],
            ["--simulated"],
            ["--mock", "--simulated", "--port", "/dev/ttyACM0"],
            ["--mock", "--simulated", "--deadman-ms", "99"],
            ["--mock", "--simulated", "--deadman-ms", "10001"],
            ["--mock", "--simulated", "--joint-speed", "nan"],
            ["--mock", "--simulated", "--joint-accel", "0"],
            ["--mock", "--simulated", "--stop-accel", "1"],
            ["--mock", "--simulated", "--limits", "[[0,1]]"],
            ["--mock", "--simulated", "--limits", "[[0,1],[2,1],[0,1],[0,1],[0,1],[0,1]]"],
        ):
            with self.assertRaises(SystemExit), patch.object(sys, "stderr", io.StringIO()):
                so.options(args)


if __name__ == "__main__":
    unittest.main()
