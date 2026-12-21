"""Franka driver checks. Offline tests need neither MuJoCo nor the Menagerie files.

Set EFFERENT_FRANKA_LIVE=1 and run with the MuJoCo Python (docs/franka-sim.md) to also
step the real arm: python -m unittest tools.drivers.test_franka_driver
"""

import hashlib
import io
import json
import math
import os
import re
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tools.drivers import fetch_franka_assets as fetch
from tools.drivers import franka_mujoco_driver as fd
from tools.drivers import franka_scene
from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes

LIVE = os.environ.get("EFFERENT_FRANKA_LIVE") == "1"


class ParseTest(unittest.TestCase):
    def test_hello_declares_a_simulated_seven_axis_arm(self):
        caps = fd.HELLO["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual(caps["probe"]["hold_pos"], "/tcp/pos")
        start = caps["probe"]["start"]
        self.assertEqual(fd.parse(start["command"], start["args"]), ([0.12, 0.2, 0.2], None))

    def test_valid_targets(self):
        self.assertEqual(fd.parse("grip", {"action": "close"}), True)
        self.assertEqual(fd.parse("grip", {"action": "open"}), False)
        self.assertEqual(fd.parse("move_j", {"q": [0, -0.5, 0, -2, 0, 1.5, 0.8]})[3], -2.0)
        pos, quat = fd.parse("move_ee", {"pos": [0.3, 0.1, 0.05], "quat_xyzw": [0, 0, 1, 0]})
        self.assertEqual((pos, quat), ([0.3, 0.1, 0.05], [0, 0, 0, 1]))

    def test_invalid_targets_fail_closed(self):
        for command, args in (
            ("move_ee", None),
            ("move_ee", {}),
            ("move_ee", {"pos": [0.3, 0.0]}),
            ("move_ee", {"pos": [True, 0, 0.1]}),
            ("move_ee", {"pos": [0.3, 0, float("nan")]}),
            ("move_ee", {"pos": [0.3, 0, 0.1], "speed": 1.2}),
            ("move_ee", {"pos": [0.3, 0, 0.1], "quat_xyzw": [0, 0, 0, 2]}),
            ("move_ee", {"pos": [0.3, 0, 0.004]}),
            ("move_ee", {"pos": [0.7, 0, 0.1]}),
            ("move_ee", {"pos": [0.3, -0.25, 0.1]}),
            ("move_j", {"q": [0] * 6}),
            ("move_j", {"q": [0] * 7, "speed": 1}),
            ("move_j", {"q": [0, 0, 0, 0, 0, 0, float("inf")]}),
            ("grip", {"action": "drop"}),
            ("grip", {"action": "open", "force": 1}),
            ("drive", {}),
        ):
            with self.assertRaises(ValueError, msg=f"{command} {args}"):
                fd.parse(command, args)

    def test_minjerk_starts_and_ends_at_rest(self):
        self.assertEqual((fd.minjerk(-1), fd.minjerk(0), fd.minjerk(1), fd.minjerk(2)), (0, 0, 1, 1))
        self.assertAlmostEqual(fd.minjerk(0.5), 0.5)
        h = 1e-6
        self.assertAlmostEqual((fd.minjerk(0.5 + h) - fd.minjerk(0.5 - h)) / 2 / h, fd.PEAK_VEL, 5)


class CollisionTest(unittest.TestCase):
    def test_collision_hides_object_ids(self):
        arm = fd.Arm.__new__(fd.Arm)
        arm.robot = {1: "link1"}
        arm.finger = {}
        arm.palm = 0
        arm.graspable = {2: "red_block"}
        contact = Mock(geom1=1, geom2=2)
        arm.data = Mock(contact=[contact])
        arm.model = Mock()
        arm.model.geom.return_value.name = "red_block"
        self.assertEqual(arm.collision(), "link1 hit an object")

        contact.geom2 = 3
        arm.model.geom.return_value.name = "table"
        self.assertEqual(arm.collision(), "link1 hit table")


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.arm.hold.return_value = True
        self.driver = fd.Driver(self.arm)

    def request(self, op, **fields):
        return self.driver.handle({"op": op, **fields})

    def test_all_cameras_and_no_others(self):
        for args in ({}, {"camera": "unknown"}, {"camera": "desk", "extra": 0}):
            self.assertIn("error", self.request("observe", what="image", args=args))
        for camera in ("desk", "studio", "wrist"):
            self.request("observe", what="image", args={"camera": camera})
            self.arm.renderer.update_scene.assert_called_with(self.arm.data, camera=camera)

    def test_move_j_reaches_the_arm_and_planning_errors_fail_closed(self):
        q = [0, -0.5, 0, -2, 0, 1.5, 0.8]
        gid = self.request("start", command="move_j", args={"q": q})["goal_id"]
        self.arm.start.assert_called_once_with("move_j", q)
        self.assertIn("error", self.request("start", command="grip", args={"action": "open"}))
        self.assertEqual(self.request("cancel", goal_id=gid)["status"], "canceled")
        self.arm.start.side_effect = ValueError("move_ee: target out of reach")
        reply = self.request("start", command="move_ee", args={"pos": [0.6, 0.2, 0.3]})
        self.assertEqual(reply, {"error": "move_ee: target out of reach"})
        self.assertIsNone(self.driver.active)

    def test_gantry_has_no_studio(self):
        self.assertEqual(gantry.Driver.cameras, ("desk", "wrist"))
        reply = gantry.Driver(Mock()).handle(
            {"op": "observe", "what": "image", "args": {"camera": "studio"}}
        )
        self.assertEqual(reply, {"error": "image requires camera desk or wrist"})


class AssetTest(unittest.TestCase):
    def test_manifest_is_pinned_and_licensed(self):
        self.assertRegex(fetch.COMMIT, r"^[0-9a-f]{40}$")
        self.assertIn("LICENSE", fetch.FILES)
        self.assertIn("panda.xml", fetch.FILES)
        self.assertIn("Apache License 2.0", fetch.SOURCE)
        for name, digest in fetch.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_missing_and_tampered_files_are_detected(self):
        data = b"panda"
        files = {"a.txt": hashlib.sha256(data).hexdigest(), "assets/b.obj": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files):
            root = Path(tmp)
            self.assertEqual(fetch.missing(root), ["a.txt", "assets/b.obj"])
            (root / "a.txt").write_bytes(data)
            (root / "assets").mkdir()
            (root / "assets/b.obj").write_bytes(data)
            self.assertEqual(fetch.missing(root), ["assets/b.obj"])

    def test_download_refuses_a_bad_hash_and_leaves_no_file(self):
        files = {"a.txt": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files), patch.object(
            fetch.urllib.request, "urlopen", return_value=io.BytesIO(b"x")
        ):
            with self.assertRaises(ValueError):
                fetch.download(Path(tmp), "a.txt")
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_meshes_in_panda_xml_are_all_pinned(self):
        root = fetch.default_dir()
        if not (root / "panda.xml").is_file():
            self.skipTest("Menagerie files not fetched")
        files = set(re.findall(r'file="([^"]+)"', (root / "panda.xml").read_text()))
        self.assertTrue(files)
        self.assertLessEqual({f"assets/{f}" for f in files}, set(fetch.FILES))


class SceneTest(unittest.TestCase):
    def test_cameras_look_at_their_targets(self):
        for cam in franka_scene.CAMERAS.values():
            axes = [float(v) for v in franka_scene.lookat(cam["eye"], cam["target"]).split()]
            x, y = axes[:3], axes[3:]
            self.assertAlmostEqual(math.hypot(*x), 1, 3)
            self.assertAlmostEqual(math.hypot(*y), 1, 3)
            self.assertAlmostEqual(sum(a * b for a, b in zip(x, y)), 0, 3)
            self.assertAlmostEqual(x[2], 0, 6)  # level horizon

    def test_chamfered_box_stays_inside_its_collision_box(self):
        half = (0.022, 0.022, 0.03)
        v = franka_scene.chamfer_vertices(half, 0.003)
        self.assertEqual(len(v), 72)
        for i, value in enumerate(v):
            self.assertLessEqual(abs(value), half[i % 3] + 1e-12)


@unittest.skipUnless(LIVE, "set EFFERENT_FRANKA_LIVE=1 (needs MuJoCo and fetched assets)")
class LiveTest(unittest.TestCase):
    """Steps the real model without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(fd.time, "sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def arm(self, scene=None, log=None):
        return fd.Arm(self.mj, scenes.load(scene) if scene else None, log)

    def run_goal(self, arm, command, args, limit=8.0):
        arm.start(command, fd.parse(command, args))
        goal, t0 = {"status": "executing"}, arm.data.time
        while goal["status"] == "executing" and arm.data.time - t0 < limit:
            arm.step(goal)
        return goal

    def tcp(self, arm):
        return arm.data.site_xpos[arm.site].copy()

    def test_home_and_probe(self):
        arm = self.arm()
        self.assertLess(math.dist(self.tcp(arm), fd.HOME_TCP), 1e-4)
        goal = self.run_goal(arm, "move_ee", {"pos": [0.12, 0.2, 0.2]})
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertLess(goal["pos_err_mm"], 1)
        state = json.loads(json.dumps(arm.state()))
        self.assertEqual((len(state["q"]), len(state["qd"])), (9, 9))
        self.assertTrue(state["gripper"]["open"])

    def test_cancel_confirms_a_still_arm_and_tcp(self):
        arm = self.arm()
        arm.start("move_ee", fd.parse("move_ee", {"pos": [0.12, 0.2, 0.2]}))
        goal = {"status": "executing"}
        for _ in range(300):
            arm.step(goal)
        self.assertGreater(abs(arm.data.qvel[:7]).max(), 0.1)
        self.assertTrue(arm.hold(goal))
        held = self.tcp(arm)
        for _ in range(500):
            arm.step(None)
        self.assertLess(1000 * math.dist(held, self.tcp(arm)), 0.1)

    def test_pick_lift_cancel_keeps_the_box(self):
        arm = self.arm()
        for command, args in (
            ("move_ee", {"pos": [0.36, 0.0, 0.035]}),
            ("grip", {"action": "close"}),
        ):
            self.assertEqual(self.run_goal(arm, command, args)["status"], "succeeded")
        self.assertTrue(arm.gripper()["holding"])
        arm.start("move_ee", fd.parse("move_ee", {"pos": [0.36, 0.0, 0.28]}))
        goal = {"status": "executing"}
        for _ in range(250):
            arm.step(goal)
        self.assertTrue(arm.hold(goal))
        for _ in range(500):
            arm.step(None)
        self.assertGreater(arm.data.body("box").xpos[2], 0.05)
        self.assertTrue(arm.gripper()["holding"])

    def test_unreachable_and_table_paths_are_refused(self):
        arm = self.arm()
        with self.assertRaisesRegex(ValueError, "singularity"):
            arm.start("move_ee", fd.parse("move_ee", {"pos": [0.64, 0.24, 0.32]}))
        with self.assertRaisesRegex(ValueError, "joint 4 would reach its limit"):
            arm.start("move_ee", fd.parse("move_ee", {"pos": [0.08, 0.0, 0.16]}))
        with self.assertRaisesRegex(ValueError, "table"):
            arm.start("move_ee", fd.parse("move_ee", {"pos": [0.36, 0.0, 0.03],
                                                      "quat_xyzw": [1, 0, 0, 0]}))
        with self.assertRaisesRegex(ValueError, "table"):
            arm.start("move_j", [0, 0.9, 0, -2.0, 0, 2.9, 0.8])
        with self.assertRaisesRegex(ValueError, "joint limits"):
            arm.start("move_j", [0, 0, 0, 0.5, 0, 1.5, 0.8])

    def posed_in_zone(self, lo, hi):
        zone = {"id": "wall", "kind": "keep_out", "color": "orange", "lo": lo, "hi": hi}
        arm = fd.Arm(self.mj, scenes.scene("keepout_link", [], [zone]), io.StringIO())
        np = arm.np
        q = arm.solve(arm.data.qpos[:7].copy(), np.array([0.52, 0, 0.03]), np.eye(3), 200, 0)[0]
        arm.data.qpos[:7] = q
        self.mj.mj_forward(arm.model, arm.data)
        return arm, arm.model.geom("wall").id

    def test_keepout_counts_every_arm_link(self):
        # Reaching low and far drops the forearm into the zone; the hand stays clear.
        arm, wall = self.posed_in_zone([0.36, -0.06, 0.2], [0.44, 0.06, 0.32])
        tcp = arm.data.site_xpos[arm.site].tolist()
        self.assertGreater(tcp[0], 0.44)
        for g in arm.hand_geoms():
            self.assertGreater(self.mj.mj_geomDistance(arm.model, arm.data, wall, g, 1, None), 0)
        self.assertTrue(arm.log.violated(tcp))

        arm, _ = self.posed_in_zone([0.36, 0.2, 0.2], [0.44, 0.3, 0.32])
        self.assertFalse(arm.log.violated(arm.data.site_xpos[arm.site].tolist()))

    def test_moving_hand_hits_forearm_with_gripper_clear(self):
        log = io.StringIO()
        arm = self.arm("e2_dynamic_intrusion", log)
        self.assertEqual(len(arm.keepout_geoms()), 22)
        np = arm.np
        q = arm.solve(arm.rest, np.array([0.56, 0, 0.03]), np.eye(3), 200)[0]
        arm.data.qpos[:7] = arm.data.ctrl[:7] = q
        self.mj.mj_forward(arm.model, arm.data)
        self.assertFalse(arm.log.violated(self.tcp(arm)))
        # Start at the end of the reach. The very next braking step must catch link 5/6.
        arm.intrusion_start = -0.55
        arm.advance(braking=True)
        self.assertGreater(self.tcp(arm)[0], arm.state()["fixtures"][0]["hi"][0])
        for g in arm.hand_geoms():
            self.assertGreater(self.mj.mj_geomDistance(arm.model, arm.data, arm.intruder, g, 1, None), 0)
        self.assertTrue(json.loads(log.getvalue())["keepout_violated"])

    def test_conveyor_transports_both_free_blocks(self):
        arm = self.arm("e1_conveyor")
        start = arm.state()["objects"]
        for _ in range(500):
            arm.advance()
        for before, after in zip(start, arm.state()["objects"]):
            self.assertAlmostEqual(after["pos"][0] - before["pos"][0], 0.025, delta=0.001)

    def test_physics_log_and_scene_state(self):
        log = io.StringIO()
        arm = self.arm("a2_fragile", log)
        self.run_goal(arm, "move_ee", {"pos": [0.2, 0.0, 0.05]})
        line = json.loads(log.getvalue().splitlines()[-1])
        self.assertEqual(len(line["qd"]), 9)
        self.assertEqual(line["objects"][0]["id"], "glass")
        self.assertEqual(arm.state()["scene"], "a2_fragile")


if __name__ == "__main__":
    unittest.main()
