"""Offline checks plus optional CPU MuJoCo tests (EFFERENT_XARM7_LIVE=1)."""

import io
import json
import math
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tools.drivers import fetch_xarm7_assets as assets
from tools.drivers import xarm7_mujoco_driver as driver
from tools.drivers import xarm7_scene


class AssetsTest(unittest.TestCase):
    def test_manifest_and_license(self):
        self.assertEqual(assets.COMMIT, "c78175e250ba36b0c131b8886bdce64eb77bb22a")
        self.assertEqual(len(assets.FILES), 24)
        self.assertIn("xarm7.xml", assets.FILES)
        self.assertEqual(assets.FILES["LICENSE"],
                         "4fe659325706d0fc41592c8743d085a0bdf778056249f2a108943d22be916fb2")
        self.assertIn("BSD-3-Clause", assets.SOURCE)
        self.assertIn(assets.COMMIT, assets.SOURCE)
        for digest in assets.FILES.values():
            self.assertRegex(digest, "^[0-9a-f]{64}$")

    def test_bad_download_does_not_replace_cached_file(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(assets.urllib.request, "urlopen") as get:
            root = Path(tmp)
            (root / "LICENSE").write_bytes(b"old")
            get.return_value = io.BytesIO(b"bad")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                assets.download(root, "LICENSE")
            self.assertEqual((root / "LICENSE").read_bytes(), b"old")
            with self.assertRaises(FileNotFoundError):
                xarm7_scene.load(None, None, root)


class CollisionTest(unittest.TestCase):
    def test_collision_hides_object_ids(self):
        arm = driver.Arm.__new__(driver.Arm)
        arm.robot = {1: "link1"}
        arm.finger = {}
        arm.graspable = {2: "red_block"}
        contact = Mock(geom=(1, 2))
        arm.data = Mock(contact=[contact])
        arm.model = Mock()
        arm.model.geom.return_value.name = "red_block"
        self.assertEqual(arm.collision(), "link1 hit an object")

        contact.geom = (1, 3)
        arm.model.geom.return_value.name = "table"
        self.assertEqual(arm.collision(), "link1 hit table")


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.arm.hold.return_value = True
        self.driver = driver.Driver(self.arm)

    def request(self, op, **kw):
        return self.driver.handle(dict(op=op, **kw))

    def start(self):
        return self.request("start", **driver.HELLO["capabilities"]["probe"]["start"])["goal_id"]

    def test_hello(self):
        hello = driver.HELLO
        self.assertEqual((hello["op"], hello["version"], hello["deadman_ms"]), ("hello", 1, 500))
        caps = hello["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual(caps["probe"]["hold_pos"], "/tcp/pos")
        self.assertEqual([cmd["name"] for cmd in caps["commands"]], ["move_ee", "move_j", "grip"])

    def test_bad_commands_never_start(self):
        for command, args in (
            ("move_j", {"q": [0] * 6}), ("move_j", {"q": [math.inf] * 7}),
            ("move_ee", {"pos": [0.3, 0, -0.01]}), ("move_ee", {"pos": [0.3, True, 0.1]}),
            ("move_ee", {"pos": [0.3, 0, 0.1], "quat_xyzw": [0] * 4}),
            ("grip", {"action": "drop"}), ("set_state", {}),
        ):
            self.assertIn("error", self.request("start", command=command, args=args))
        self.arm.start.assert_not_called()

    def test_cancel_isolated_and_confirmed(self):
        gid = self.start()
        self.assertIn("error", self.request("start", command="grip", args={"action": "open"}))
        self.assertIn("error", self.request("cancel", goal_id="unknown"))
        self.arm.hold.assert_not_called()
        result = self.request("cancel", goal_id=gid)
        self.assertEqual(result["status"], "canceled")
        self.assertIs(result["confirmed"], True)
        other = self.start()
        self.assertEqual(self.request("cancel", goal_id=gid), result)
        self.assertEqual(self.request("goal", goal_id=other)["status"], "executing")
        self.arm.hold.assert_called_once()

    def test_deadman_and_eof_latch_after_hold(self):
        for reason in ("deadman timeout", "EOF", "physics failed"):
            with self.subTest(reason=reason):
                self.driver = driver.Driver(self.arm)
                gid = self.start()
                if reason == "deadman timeout":
                    self.driver.watchdog(self.driver.last_rx + 0.5)
                else:
                    self.driver.trip(reason)
                self.assertEqual(self.request("alive")["fault"], "fatal")
                self.assertEqual(self.request("recover")["fault"], "fatal")
                goal = self.request("goal", goal_id=gid)
                self.assertEqual((goal["status"], goal["message"]), ("aborted", reason))
                self.assertIs(goal["confirmed"], True)
        self.assertEqual(self.arm.hold.call_count, 3)

    def test_unconfirmed_or_failed_hold_locks_out_recovery(self):
        for failure in (False, RuntimeError("stop")):
            self.driver = driver.Driver(self.arm)
            self.arm.hold.side_effect = [failure]
            gid = self.start()
            self.assertEqual(self.request("cancel", goal_id=gid)["fault"], "fatal")
            self.assertIs(self.request("goal", goal_id=gid)["confirmed"], False)
            self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_protective_stop_requires_another_hold_on_recovery(self):
        self.start()
        self.driver.stop("aborted", "contact", "recoverable")
        self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertEqual(self.arm.hold.call_count, 2)
        self.assertEqual(self.request("alive"), {"ok": True})


@unittest.skipUnless(os.getenv("EFFERENT_XARM7_LIVE") == "1", "requires cached MuJoCo xArm 7")
class LiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco
        cls.mj = mujoco

    def run_goal(self, arm, cmd, **args):
        arm.start(cmd, driver.Driver.parse(cmd, args))
        goal = {"status": "executing"}
        for _ in range(3000):
            arm.step(goal)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", goal)
        return goal

    def test_native_grasp_and_hold_during_lift(self):
        arm = driver.Arm(self.mj)
        self.assertTrue(arm.gripper()["open"])
        self.run_goal(arm, "move_ee", pos=[0.36, 0, 0.01], quat_xyzw=[0, 0, 0, 1])
        grip = self.run_goal(arm, "grip", action="close")["result"]
        self.assertTrue(grip["holding"])
        self.assertGreater(min(grip["normal_n"]), 0.1)
        arm.start("move_ee", ([0.36, 0, 0.18], None))
        goal = {"status": "executing"}
        for _ in range(300):
            arm.step(goal)
        self.assertTrue(arm.hold(goal))
        for _ in range(500):
            arm.step(None)
        self.assertTrue(arm.gripper()["holding"])
        self.assertGreater(arm.state()["box"]["pos"][2], 0.06)
        self.assertTrue(self.run_goal(arm, "grip", action="open")["result"]["open"])

    def test_linkage_closes_without_driving_load_into_table(self):
        part = dict(id="part", shape="cylinder", color="blue", pos=[0.30, -0.18, 0.04],
                    size_m=[0.05, 0.05, 0.08], mass_kg=0.12, friction=0.9, fragile=False)
        arm = driver.Arm(self.mj, xarm7_scene.scenes.scene("bench", [part], []))
        self.run_goal(arm, "move_ee", pos=[0.30, -0.18, 0.20])
        self.run_goal(arm, "move_ee", pos=[0.30, -0.18, 0.04])
        arm.start("grip", True)
        goal = {"status": "executing"}
        peak = 0.0
        for _ in range(1000):
            arm.step(goal)
            for a, b, force in arm.contacts():
                if arm.table in (a, b):
                    peak = max(peak, force)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertTrue(goal["result"]["holding"])
        self.assertLess(peak, 6.0)
        self.run_goal(arm, "move_ee", pos=[0.30, -0.18, 0.16])
        self.assertGreater(arm.data.body("part").xpos[2], 0.14)

    def test_mid_grip_cancel_and_all_velocity_channels(self):
        arm = driver.Arm(self.mj)
        ctl = driver.Driver(arm)
        gid = ctl.handle(dict(op="start", command="grip", args={"action": "close"}))["goal_id"]
        for _ in range(150):
            arm.step(ctl.active)
        self.assertFalse(arm.still())
        self.assertTrue(ctl.handle(dict(op="cancel", goal_id=gid))["confirmed"])
        self.assertTrue(arm.still())
        for i in range(13):
            arm.data.qvel[i] = 0.001
            self.assertFalse(arm.still())
            arm.data.qvel[i] = 0

    def test_residual_tcp_rotation_blocks_confirmation(self):
        arm = driver.Arm(self.mj)
        # Individual joint speeds are below threshold, but their rotations add.
        arm.data.qvel[[0, 2]] = 9e-5
        self.mj.mj_forward(arm.model, arm.data)
        self.assertFalse(arm.still())
        with patch.object(arm, "advance"), patch.object(driver.time, "sleep"):
            self.assertFalse(arm.hold(None))

    def test_blocked_descent_requires_recovery(self):
        arm = driver.Arm(self.mj)
        self.run_goal(arm, "grip", action="close")
        ctl = driver.Driver(arm)
        result = ctl.handle(dict(op="start", command="move_ee", args={"pos": [0.36, 0, 0.005]}))
        goal = ctl.goals[result["goal_id"]]
        for _ in range(1500):
            ctl.handle({"op": "alive"})
            arm.step(goal)
            if goal["status"] == "aborted":
                break
        self.assertTrue(goal["protective"])
        ctl.stop("aborted", goal["message"], "recoverable")
        self.assertTrue(goal["confirmed"])
        self.assertTrue(arm.still())
        self.assertEqual(ctl.handle({"op": "alive"})["fault"], "recoverable")
        self.assertEqual(ctl.handle({"op": "recover"}), {"ok": True})

    def test_planning_rejections_leave_servos_untouched(self):
        arm = driver.Arm(self.mj)
        ctrl = arm.data.ctrl.copy()
        for i, target, reason in [(1, 3, "joint limits"), (1, 1, "table"), (5, -0.5, "singularity")]:
            q = arm.rest.copy()
            q[i] = target
            with self.assertRaisesRegex(ValueError, reason):
                arm.start("move_j", q)
        with self.assertRaisesRegex(ValueError, "singularity"):
            arm.start("move_ee", ([0.64, 0.24, 0.32], None))
        self.assertTrue((arm.data.ctrl == ctrl).all())

    def test_forearm_only_crossing_and_clear_control(self):
        log = io.StringIO()
        arm = driver.Arm(self.mj, xarm7_scene.scene("keepout"), log)
        self.assertEqual(len(arm.keepout_geoms()), 17)
        self.assertEqual(len(arm.hand_geoms()), 9)
        self.assertFalse(arm.log.violated(arm.tcp()["pos"]))
        guard = arm.model.geom("guard").id
        q = arm.rest.tolist()
        q[0] = -0.30
        self.run_goal(arm, "move_j", q=q)
        overlaps = [arm.robot[g] for g in arm.keepout_geoms()
                    if self.mj.mj_geomDistance(arm.model, arm.data, guard, g, 1, None) <= 0]
        self.assertEqual(overlaps, ["link5"])
        self.assertTrue(arm.state()["keepout_violated"])
        self.assertGreater(arm.tcp()["pos"][0], 0.19)
        arm.advance(braking=True)
        row = json.loads(log.getvalue().splitlines()[-1])
        self.assertTrue(row["braking"] and row["keepout_violated"])
        q[0] = 0.30
        self.run_goal(arm, "move_j", q=q)
        self.assertFalse(arm.log.violated(arm.tcp()["pos"]))


if __name__ == "__main__":
    unittest.main()
