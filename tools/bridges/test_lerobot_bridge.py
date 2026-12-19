"""Deterministic tests of the mock-only LeRobot bridge."""

import io
import json
import math
import sys
import unittest
from unittest.mock import patch

from tools.bridges import lerobot_bridge as lb


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.configure()

    def configure(self, preset="so101", *flags):
        self.now = 10.0
        cfg = lb.options(["--mock", "--simulated", "--preset", preset, *flags])
        self.topo = lb.Topology(lb.PRESETS[preset])
        self.robot = lb.MockRobot(self.topo, lambda: self.now)
        self.bridge = lb.Bridge(cfg, self.topo, self.robot, lambda: self.now, self.sleep)

    def sleep(self, dt):
        self.now += dt

    def advance(self, seconds):
        for i in range(round(seconds / lb.POLL)):
            self.sleep(lb.POLL)
            self.bridge.tick()
            if i % 20 == 0:
                self.request("alive")

    def request(self, op, **kw):
        reply = lb.respond(self.bridge, json.dumps({"id": 7, "op": op, **kw}))
        self.assertEqual(reply.pop("id"), 7)
        return reply

    def start(self, command="move_j", **args):
        return self.request("start", command=command, args=args)

    def state(self):
        return self.request("observe", what="state", args={})["data"]

    def target(self, value=0.2):
        return [value * (-1) ** i for i in range(len(self.topo.joints))]

    def move(self, q=None):
        return self.start(q=q or self.target())["goal_id"]

    def goal(self, gid):
        return self.request("goal", goal_id=gid)["status"]

    def assert_locked(self, gid, fault="fatal"):
        self.assertEqual(self.goal(gid), "aborted")
        for op in ("alive", "start", "recover", "alive"):
            self.assertEqual(self.request(op, command="move_j", args={"q": self.target()})["fault"], fault)

    def test_every_preset_declares_simulation_and_runs_its_probe(self):
        for preset, joints, arms in (
            ("so101", 5, ["arm"]),
            ("koch", 5, ["arm"]),
            ("aloha_bimanual", 12, ["left", "right"]),
            ("openarm_7dof", 7, ["arm"]),
        ):
            with self.subTest(preset):
                self.configure(preset)
                hello = self.bridge.hello()
                caps = hello["capabilities"]
                self.assertEqual((hello["version"], hello["driver"], hello["deadman_ms"]), (1, "lerobot", 500))
                self.assertEqual(hello["robot"], f"{preset}-mock")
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
                self.assertEqual(probe["hold_pos"], f"/tcp/{arms[0]}/pos")
                self.assertEqual(probe["conflict"], probe["start"])
                state = self.state()
                self.assertEqual(len(state["joints"]["names"]), joints)
                self.assertEqual(sorted(state["tcp"]), sorted(arms))
                self.assertEqual(len(state["grippers"]), len(arms))
                before = state["tcp"][arms[0]]["pos"]
                gid = self.start(**probe["start"]["args"])["goal_id"]
                self.advance(2.5)
                self.assertEqual(self.goal(gid), "succeeded")
                after = self.state()
                self.assertEqual(after["joints"]["pos"], probe["start"]["args"]["q"])
                self.assertEqual(len(after["tcp"][arms[0]]["pos"]), 3)
                # The probe turns the first joint, a base yaw, so the hold point moves.
                self.assertGreater(math.dist(before, after["tcp"][arms[0]]["pos"]), 0.01)

    def test_so101_forward_kinematics_follows_the_urdf_chain(self):
        x, y, z = lb.forward(lb.SO101.chain, [0] * 5)
        self.assertAlmostEqual(x, 0.3914, delta=0.001)
        self.assertAlmostEqual(y, 0, delta=0.001)
        self.assertAlmostEqual(z, 0.2265, delta=0.001)

    def test_refuses_to_start_without_mock_and_simulated(self):
        for args in (
            [],
            ["--mock"],
            ["--simulated"],
            ["--preset", "so101"],
            ["--mock", "--simulated", "--port", "/dev/ttyACM0"],
            ["--mock", "--simulated", "--preset", "unknown"],
            ["--mock", "--simulated", "--deadman-ms", "99"],
            ["--mock", "--simulated", "--joint-speed", "nan"],
            ["--mock", "--simulated", "--joint-accel", "0"],
        ):
            with self.assertRaises(SystemExit), patch.object(sys, "stderr", io.StringIO()):
                lb.options(args)

    def test_soft_limits_and_invalid_arguments_do_not_move(self):
        for preset in lb.PRESETS:
            with self.subTest(preset):
                self.configure(preset)
                n = len(self.topo.joints)
                for i, (lo, hi) in enumerate(self.topo.limits[:n]):
                    for x in (lo - 0.001, hi + 0.001):
                        q = [0.0] * n
                        q[i] = x
                        self.assertIn("outside soft limits", self.start(q=q)["error"])
                for q in ([0] * (n - 1), [0] * (n + 1), [True] + [0] * (n - 1), [math.nan] * n, "abc", None):
                    self.assertIn("error", self.start(q=q))
                self.assertIn("error", self.start(q=[0] * n, speed=1))
                for args in ({"action": "half"}, {"action": "open", "force": 1}, {"action": "open", "gripper": "x"}):
                    self.assertIn("error", self.start("grip", **args))
                self.assertIn("error", self.start("move_ee"))
                self.assertIn("error", self.request("observe", what="image", args={}))
                self.assertIn("error", self.request("cancel", goal_id="1"))
                self.assertIsNone(self.bridge.active)
                self.advance(0.1)
                self.assertEqual(self.robot.goal, self.robot.pos)
                self.assertTrue(self.bridge.still())

    def test_streamed_trapezoid_respects_speed_and_acceleration(self):
        self.configure("openarm_7dof", "--joint-speed", "0.4", "--joint-accel", "1.0")
        q = [0.6, -0.3, 0.45, 0.2, -0.15, 0.3, 0.1]
        gid = self.move(q)
        dt, goals, path, servo = 0.01, [self.robot.goal[:7]], [], 0.0
        for _ in range(int(2.8 / dt)):
            self.advance(dt)
            goals.append(self.robot.goal[:7])
            path.append(self.robot.pos[:7])
            servo = max(servo, *map(abs, self.robot.vel))
        self.assertEqual(self.goal(gid), "succeeded")
        speed = [[(b - a) / dt for a, b in zip(g0, g1)] for g0, g1 in zip(goals, goals[1:])]
        accel = [[(b - a) / dt for a, b in zip(v0, v1)] for v0, v1 in zip(speed, speed[1:])]
        self.assertLessEqual(max(abs(x) for v in speed for x in v), 0.4 + 1e-6)
        self.assertLessEqual(max(abs(x) for a in accel for x in a), 1.0 + 1e-6)
        self.assertLessEqual(servo, 0.4 * 1.05)
        self.assertEqual(self.state()["joints"]["pos"], q)
        # Every joint covers the same fraction of its travel, so they arrive together.
        for pos in path[::20]:
            fractions = [p / t for p, t in zip(pos, q)]
            self.assertLess(max(fractions) - min(fractions), 0.06)

    def test_cancel_confirms_a_held_stop_without_drift(self):
        for preset in ("so101", "aloha_bimanual"):
            with self.subTest(preset):
                self.configure(preset)
                gid = self.move()
                self.advance(0.6)
                self.assertGreater(max(map(abs, self.robot.vel)), 0.1)
                before = self.now
                self.assertEqual(self.request("cancel", goal_id=gid)["status"], "canceled")
                self.assertGreater(self.now - before, lb.SETTLE)
                self.assertTrue(self.bridge.still())
                self.assertTrue(self.bridge.holding())
                tcp = self.state()["tcp"]
                self.advance(1.0)
                for arm, pose in self.state()["tcp"].items():
                    self.assertLess(math.dist(tcp[arm]["pos"], pose["pos"]), 1e-9)
                self.assertEqual(self.request("cancel", goal_id=gid)["status"], "canceled")
                self.assertEqual(self.request("alive"), {"ok": True})
                self.assertIn("goal_id", self.start(q=[0] * len(self.topo.joints)))

    def test_unconfirmed_stop_latches_a_fatal_fault(self):
        gid = self.move()
        self.advance(0.5)
        step = self.robot.step

        def runaway(dt):
            self.robot.goal[3] += 0.05 * dt
            step(dt)

        with patch.object(self.robot, "step", runaway):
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

    def test_bimanual_grip_names_one_gripper_and_reports_holding(self):
        self.configure("aloha_bimanual")
        gid = self.start("grip", action="open")["goal_id"]
        self.advance(4.5)
        reply = self.request("goal", goal_id=gid)
        self.assertEqual(reply["status"], "succeeded")
        self.assertEqual(sorted(reply["result"]), ["left_gripper", "right_gripper"])
        for result in reply["result"].values():
            self.assertAlmostEqual(result["pos"], 1.5, delta=lb.TOL)
            self.assertFalse(result["holding"])
        self.robot.jaw_stop["left_gripper"] = 0.6
        gid = self.start("grip", action="close", gripper="left_gripper")["goal_id"]
        self.advance(4.5)
        self.assertEqual(self.request("goal", goal_id=gid)["result"], {"left_gripper": {"pos": 0.6, "holding": True}})
        self.assertEqual(self.state()["grippers"], {"left_gripper": {"pos": 0.6}, "right_gripper": {"pos": 1.5}})
        self.robot.jaw_stop.clear()
        gid = self.start("grip", action="close")["goal_id"]
        self.advance(4.5)
        self.assertEqual(
            self.request("goal", goal_id=gid)["result"],
            {name: {"pos": 0.0, "holding": False} for name in ("left_gripper", "right_gripper")},
        )

    def test_deadman_and_eof_stop_and_latch(self):
        for eof in (False, True):
            with self.subTest(eof=eof):
                self.configure()
                gid = self.move()
                self.advance(0.5)
                if eof:
                    self.bridge.shutdown()
                else:
                    self.sleep(0.51)
                    self.assertIn("deadman", self.request("alive")["error"])
                    self.advance(0.3)
                self.assertTrue(self.bridge.stopped)
                self.assertTrue(self.bridge.still())
                pos = self.robot.pos.copy()
                self.sleep(1)
                self.bridge.tick()
                self.assertEqual(self.robot.pos, pos)
                self.assert_locked(gid)
                self.assertIn("error", self.request("cancel", goal_id=gid))

    def test_invalid_requests_do_not_feed_the_deadman(self):
        gid = self.move()
        self.sleep(0.3)
        for line in (b'{"id":', b"{}", b'{"id":true}', b'{"id":0}', b"\xff", b"null"):
            self.assertNotIn("id", lb.respond(self.bridge, line))
        self.assertEqual(lb.respond(self.bridge, b'{"op":"alive","id":4}')["id"], 4)
        self.sleep(0.45)
        self.bridge.tick()
        self.assertEqual(self.bridge.goals[gid]["status"], "executing")
        self.sleep(0.1)
        self.bridge.tick()
        self.assert_locked(gid)

    def test_overload_is_recoverable_after_a_confirmed_stop(self):
        gid = self.move()
        self.advance(0.5)
        self.robot.external[2] = 1.0
        self.advance(0.05)
        reply = self.request("alive")
        self.assertEqual(reply["fault"], "recoverable")
        self.assertIn("elbow_flex", reply["error"])
        self.assertEqual(self.request("cancel", goal_id=gid)["status"], "aborted")
        self.assertTrue(self.bridge.stopped)
        self.assertEqual(self.start(q=[0] * 5)["fault"], "recoverable")
        # Heartbeats keep the deadman fed while a person decides.
        self.advance(2)
        self.assertEqual(self.request("recover")["fault"], "recoverable")
        self.assertFalse(self.robot.torque[2])
        self.robot.external[2] = 0.0
        self.advance(0.1)
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertTrue(all(self.robot.torque))
        self.assertEqual(self.request("alive"), {"ok": True})
        gid = self.move([0] * 5)
        self.advance(3)
        self.assertEqual(self.goal(gid), "succeeded")

    def test_brief_bus_loss_is_recoverable_and_long_loss_is_fatal(self):
        for outage, fault in ((0.05, "recoverable"), (1.0, "fatal")):
            with self.subTest(outage=outage):
                self.configure()
                gid = self.move()
                self.advance(0.5)
                self.robot.link_down = True
                self.advance(outage)
                self.robot.link_down = False
                self.advance(0.3)
                self.assertEqual(self.request("alive")["fault"], fault)
                self.assertEqual(self.goal(gid), "aborted")
                self.assertTrue(self.bridge.still())
                if fault == "recoverable":
                    self.assertTrue(self.bridge.holding())
                    self.assertEqual(self.request("recover"), {"ok": True})
                    self.assertEqual(self.request("alive"), {"ok": True})
                else:
                    self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_malformed_observation_is_fatal(self):
        gid = self.move()
        self.advance(0.3)
        read = self.robot.get_observation
        with patch.object(self.robot, "get_observation", lambda: {**read(), "wrist_flex.pos": math.nan}):
            self.advance(0.05)
        self.assertIn("invalid observation", self.request("alive")["error"])
        self.assert_locked(gid)


if __name__ == "__main__":
    unittest.main()
