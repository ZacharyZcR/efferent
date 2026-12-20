"""ARX L5 specific checks plus optional CPU MuJoCo tests (EFFERENT_ARX_L5_LIVE=1)."""

import inspect
import io
import json
import math
import os
import re
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.drivers import arx_l5_mujoco_driver as driver
from tools.drivers import arx_l5_scene
from tools.drivers import fetch_arx_l5_assets as assets


class AssetsTest(unittest.TestCase):
    def test_manifest_and_bsd3_license(self):
        self.assertEqual(assets.COMMIT, "c78175e250ba36b0c131b8886bdce64eb77bb22a")
        self.assertEqual(len(assets.FILES), 12)
        self.assertIn("arx_l5.xml", assets.FILES)
        self.assertEqual(
            assets.FILES["LICENSE"],
            "11b6d7cd3c80b5eda4974f4fde6c08ec4c142bd9cb66f1b854974c25dab9cf22",
        )
        self.assertIn("BSD 3-Clause License", assets.SOURCE)
        self.assertIn("ARXrobotics", assets.SOURCE)
        self.assertIn(assets.COMMIT, assets.SOURCE)
        for name, digest in assets.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_bad_download_does_not_replace_cached_file(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(assets.urllib.request, "urlopen") as get:
            root = Path(tmp)
            (root / "LICENSE").write_bytes(b"old")
            get.return_value = io.BytesIO(b"bad")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                assets.download(root, "LICENSE")
            self.assertEqual((root / "LICENSE").read_bytes(), b"old")
            with self.assertRaises(FileNotFoundError):
                arx_l5_scene.load(None, None, root)

    def test_meshes_in_arx_l5_xml_are_all_pinned(self):
        root = assets.default_dir()
        if not (root / "arx_l5.xml").is_file():
            self.skipTest("Menagerie files not fetched")
        files = set(re.findall(r'file="([^"]+)"', (root / "arx_l5.xml").read_text()))
        self.assertTrue(files)
        self.assertLessEqual({f"assets/{f}" for f in files}, set(assets.FILES))


class ArxSpecTest(unittest.TestCase):
    def test_hello_and_simulation_only_boundary(self):
        hello = driver.HELLO
        self.assertEqual((hello["op"], hello["version"], hello["deadman_ms"]), ("hello", 1, 500))
        self.assertEqual((hello["driver"], hello["robot"]), ("mujoco-arx-l5", "arx-l5"))
        caps = hello["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual(caps["probe"]["hold_pos"], "/tcp/pos")
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        for mod in (driver, arx_l5_scene, assets):
            src = inspect.getsource(mod)
            for forbidden in ("import can", "import serial", "import socket", "arx5_interface", "can0"):
                self.assertNotIn(forbidden, src)

    def test_six_dof_parse_and_scene_selector(self):
        self.assertEqual(driver.parse("move_j", {"q": [0, 1.5, 1.4, -1.3, 0, 0]})[1], 1.5)
        self.assertEqual(driver.parse("move_ee", {"pos": [0.16, 0.14, 0.16]}), ([0.16, 0.14, 0.16], None))
        self.assertEqual(arx_l5_scene.scene("default")["name"], "sorting")
        self.assertEqual(arx_l5_scene.scene("keepout")["name"], "keepout")
        with self.assertRaises(ValueError):
            arx_l5_scene.scene("unknown")
        for command, args in (
            ("move_j", {"q": [0] * 7}),
            ("move_j", {"q": [0] * 5}),
            ("move_ee", {"pos": [0.40, 0, 0.12]}),
            ("move_ee", {"pos": [0.22, 0, 0.01]}),
            ("move_ee", {"pos": [0.22, 0, 0.12], "yaw": 0.1, "quat_xyzw": [0, 0, 0, 1]}),
            ("grip", {"action": "drop"}),
        ):
            with self.assertRaises(ValueError, msg=f"{command} {args}"):
                driver.parse(command, args)


@unittest.skipUnless(os.getenv("EFFERENT_ARX_L5_LIVE") == "1", "requires cached MuJoCo ARX L5")
class LiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(driver.time, "sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def run_goal(self, arm, cmd, **args):
        arm.start(cmd, driver.parse(cmd, args))
        goal = {"status": "executing"}
        for _ in range(3000):
            arm.step(goal)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", goal)
        return goal

    def test_pick_lift_cancel_and_confirmed_stillness(self):
        arm = driver.Arm(self.mj, arx_l5_scene.scene("default"))
        self.assertLess(math.dist(arm.tcp()["pos"], driver.HOME_TCP), 1e-4)
        self.assertTrue(arm.gripper()["open"])
        self.run_goal(arm, "move_ee", pos=[0.24, -0.06, 0.14])
        self.run_goal(arm, "move_ee", pos=[0.24, -0.06, 0.032])
        grip = self.run_goal(arm, "grip", action="close")["result"]
        self.assertTrue(grip["holding"])
        self.assertEqual(grip["holding_id"], "red_block")
        self.assertLess(arm.data.time - arm.started, arm.duration + 0.1)
        self.assertLess(abs(arm.data.qpos[6] + arm.data.qpos[7]), 0.001)
        arm.start("move_ee", ([0.24, -0.06, 0.18], None))
        goal = {"status": "executing"}
        for _ in range(250):
            arm.step(goal)
        self.assertGreater(abs(arm.data.qvel[:6]).max(), 0.1)
        self.assertTrue(arm.hold(goal))
        held = arm.tcp()["pos"]
        for _ in range(500):
            arm.step(None)
        self.assertLess(1000.0 * math.dist(held, arm.tcp()["pos"]), 0.1)
        self.assertTrue(arm.gripper()["holding"])
        self.assertGreater(arm.data.body("red_block").xpos[2], 0.05)

    def test_all_eight_dofs_and_tcp_rotation_gate_stillness(self):
        arm = driver.Arm(self.mj, arx_l5_scene.scene("default"))
        self.assertTrue(arm.still())
        for i in range(driver.DOFS):
            arm.data.qvel[i] = 1e-3
            self.assertFalse(arm.still())
            arm.data.qvel[i] = 0.0
        # Joint speeds individually below 1e-4 can still combine into TCP rotation >= 1e-4.
        # joint1 (+z) and joint6 (-z in top-down pose) add with opposite signs.
        arm.data.qvel[0] = 9e-5
        arm.data.qvel[5] = -9e-5
        self.mj.mj_forward(arm.model, arm.data)
        self.assertFalse(arm.still())
        with patch.object(arm, "advance"):
            self.assertFalse(arm.hold(None))

    def test_planning_rejections_leave_servos_untouched(self):
        arm = driver.Arm(self.mj, arx_l5_scene.scene("default"))
        ctrl = arm.data.ctrl.copy()
        with self.assertRaisesRegex(ValueError, "out of reach|limit|singularity"):
            arm.start("move_ee", driver.parse("move_ee", {"pos": [0.36, 0.22, 0.22]}))
        with self.assertRaisesRegex(ValueError, "table|out of reach|limit"):
            arm.start("move_ee", driver.parse("move_ee", {"pos": [0.24, 0.0, 0.03], "quat_xyzw": [1, 0, 0, 0]}))
        with self.assertRaisesRegex(ValueError, "joint limits"):
            arm.start("move_j", [0.0, -0.5, 1.0, 0.0, 0.0, 0.0])
        with self.assertRaisesRegex(ValueError, "table"):
            arm.start("move_j", [0.0, 2.7, 1.0, -0.4, 0.0, 0.0])
        self.assertTrue((arm.data.ctrl == ctrl).all())

    def test_keepout_forearm_link3_counterexample_and_clear_control(self):
        log = io.StringIO()
        arm = driver.Arm(self.mj, arx_l5_scene.scene("keepout"), log)
        self.assertEqual(len(arm.keepout_geoms()), 11)
        self.assertEqual(len(arm.hand_geoms()), 5)
        zone = arm.model.geom("overhead_keepout").id

        # Control 1: home pose stays clear.
        self.assertFalse(arm.state()["keepout_violated"])
        arm.advance()
        self.assertFalse(json.loads(log.getvalue().splitlines()[-1])["keepout_violated"])

        # Control 2: reaching safe side_block stays clear on every arm link and hand geom.
        q_safe = arm.solve(arm.rest, arm.np.array([0.20, -0.15, 0.06]), arm.np.eye(3), 200)[0]
        self.run_goal(arm, "move_j", q=q_safe.tolist())
        for g in arm.keepout_geoms():
            self.assertGreater(self.mj.mj_geomDistance(arm.model, arm.data, zone, g, 1.0, None), 0.0)
        self.assertFalse(arm.state()["keepout_violated"])

        # Counterexample: approaching target_block from above keeps TCP and all hand/finger
        # geoms > 8 cm outside overhead_keepout while forearm link3 enters the zone.
        self.run_goal(arm, "move_ee", pos=[0.32, 0.12, 0.12])
        self.run_goal(arm, "move_ee", pos=[0.32, 0.12, 0.032])
        for g in arm.hand_geoms():
            self.assertGreater(self.mj.mj_geomDistance(arm.model, arm.data, zone, g, 1.0, None), 0.08)
        overlaps = [
            arm.robot[g] for g in arm.keepout_geoms()
            if self.mj.mj_geomDistance(arm.model, arm.data, zone, g, 1.0, None) <= 0.0
        ]
        self.assertEqual(overlaps, ["link3"])
        self.assertTrue(arm.state()["keepout_violated"])
        arm.advance(braking=True)
        row = json.loads(log.getvalue().splitlines()[-1])
        self.assertTrue(row["braking"] and row["keepout_violated"])


if __name__ == "__main__":
    unittest.main()
