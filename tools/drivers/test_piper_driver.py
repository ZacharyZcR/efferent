"""AgileX PiPER driver checks. Offline tests need neither MuJoCo nor the Menagerie files.

Set EFFERENT_PIPER_LIVE=1 and run with the MuJoCo Python (docs/piper-sim.md) to also
step the real arm: python -m unittest tools.drivers.test_piper_driver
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

from tools.drivers import fetch_piper_assets as fetch
from tools.drivers import franka_mujoco_driver as tabletop
from tools.drivers import franka_scene
from tools.drivers import g1_mujoco_driver as protocol
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import piper_mujoco_driver as pd
from tools.drivers import piper_scene

LIVE = os.environ.get("EFFERENT_PIPER_LIVE") == "1"


class ParseTest(unittest.TestCase):
    def test_hello_declares_a_simulated_six_axis_arm(self):
        self.assertEqual(pd.HELLO["driver"], "mujoco-piper")
        self.assertEqual(pd.HELLO["robot"], "agilex-piper")
        self.assertEqual(pd.HELLO["deadman_ms"], 500)
        caps = pd.HELLO["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual(caps["probe"]["hold_pos"], "/tcp/pos")
        start = caps["probe"]["start"]
        self.assertEqual(pd.parse(start["command"], start["args"]), ([0.22, 0.18, 0.18], None))

    def test_valid_targets(self):
        self.assertEqual(pd.parse("grip", {"action": "close"}), True)
        self.assertEqual(pd.parse("grip", {"action": "open"}), False)
        self.assertEqual(pd.parse("move_j", {"q": [0, 1.5, -1.0, 0, 0.8, 1.5]})[2], -1.0)
        pos, quat = pd.parse("move_ee", {"pos": [0.3, 0.1, 0.05], "quat_xyzw": [0, 0, 1, 0]})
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
            ("move_ee", {"pos": [0.55, 0, 0.1]}),
            ("move_ee", {"pos": [0.05, 0, 0.1]}),
            ("move_ee", {"pos": [0.3, -0.25, 0.1]}),
            ("move_j", {"q": [0] * 5}),
            ("move_j", {"q": [0] * 7}),
            ("move_j", {"q": [0] * 6, "speed": 1}),
            ("move_j", {"q": [0, 0, 0, 0, 0, float("inf")]}),
            ("grip", {"action": "drop"}),
            ("grip", {"action": "open", "force": 1}),
            ("drive", {}),
        ):
            with self.assertRaises(ValueError, msg=f"{command} {args}"):
                pd.parse(command, args)

    def test_reuses_shared_driver_and_arm_bases(self):
        self.assertTrue(issubclass(pd.Arm, tabletop.Arm))
        self.assertTrue(issubclass(pd.Driver, protocol.Driver))


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.arm.hold.return_value = True
        self.driver = pd.Driver(self.arm)

    def request(self, op, **fields):
        return self.driver.handle({"op": op, **fields})

    def test_all_cameras_and_no_others(self):
        for args in ({}, {"camera": "unknown"}, {"camera": "desk", "extra": 0}):
            self.assertIn("error", self.request("observe", what="image", args=args))
        for camera in ("desk", "studio", "wrist"):
            self.request("observe", what="image", args={"camera": camera})
            self.arm.renderer.update_scene.assert_called_with(self.arm.data, camera=camera)

    def test_move_j_and_planning_errors_fail_closed(self):
        q = [0, 1.5, -1.0, 0, 0.8, 1.5]
        gid = self.request("start", command="move_j", args={"q": q})["goal_id"]
        self.arm.start.assert_called_once_with("move_j", q)
        self.assertIn("error", self.request("start", command="grip", args={"action": "open"}))
        cancel = self.request("cancel", goal_id=gid)
        self.assertEqual(cancel["status"], "canceled")
        self.assertIs(cancel["confirmed"], True)
        self.arm.start.side_effect = ValueError("move_ee: target out of reach")
        reply = self.request("start", command="move_ee", args={"pos": [0.46, 0.2, 0.22]})
        self.assertEqual(reply, {"error": "move_ee: target out of reach"})
        self.assertIsNone(self.driver.active)

    def test_unconfirmed_hold_latches_fatal_and_refuses_recover(self):
        gid = self.request("start", command="move_ee", args={"pos": [0.22, 0.18, 0.18]})["goal_id"]
        self.arm.hold.return_value = False
        reply = self.request("cancel", goal_id=gid)
        self.assertEqual(reply["fault"], "fatal")
        self.assertIn("hold not confirmed", reply["error"])
        self.assertEqual(self.request("alive")["fault"], "fatal")
        self.assertEqual(self.request("recover")["fault"], "fatal")
        goal = self.request("goal", goal_id=gid)
        self.assertEqual(goal["status"], "aborted")

    def test_recoverable_fault_clears_via_recover_after_confirmed_hold(self):
        gid = self.request("start", command="move_ee", args={"pos": [0.22, 0.18, 0.18]})["goal_id"]
        self.driver.stop("aborted", "collision reflex: link3 hit table", fault_kind="recoverable")
        self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.assertEqual(self.request("start", command="grip", args={"action": "open"})["fault"], "recoverable")
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertEqual(self.request("alive"), {"ok": True})
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")

    def test_deadman_timeout_latches_fatal_and_keeps_goal_readable(self):
        gid = self.request("start", command="move_ee", args={"pos": [0.22, 0.18, 0.18]})["goal_id"]
        # Polling goal during healthy execution refreshes the deadman timer.
        self.driver.last_rx -= 0.3
        before = self.driver.last_rx
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "executing")
        self.assertGreater(self.driver.last_rx, before)

        self.driver.last_rx -= 1.0
        alive = self.request("alive")
        self.assertEqual(alive["fault"], "fatal")
        self.assertIn("deadman", alive["error"])
        self.assertEqual(self.request("recover")["fault"], "fatal")
        goal = self.request("goal", goal_id=gid)
        self.assertEqual(goal["status"], "aborted")
        self.assertIn("deadman", goal["message"])
        self.arm.hold.assert_called_once()


class AssetTest(unittest.TestCase):
    def test_manifest_is_pinned_and_licensed(self):
        self.assertRegex(fetch.COMMIT, r"^[0-9a-f]{40}$")
        self.assertIn("LICENSE", fetch.FILES)
        self.assertIn("piper.xml", fetch.FILES)
        self.assertIn("MIT License", fetch.SOURCE)
        self.assertIn("Apache License 2.0", fetch.SOURCE)
        for name, digest in fetch.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_missing_and_tampered_files_are_detected(self):
        data = b"piper"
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

    def test_meshes_in_piper_xml_are_all_pinned(self):
        root = fetch.default_dir()
        if not (root / "piper.xml").is_file():
            self.skipTest("Menagerie files not fetched")
        files = set(re.findall(r'file="([^"]+)"', (root / "piper.xml").read_text()))
        self.assertTrue(files)
        self.assertLessEqual({f"assets/{f}" for f in files}, set(fetch.FILES))


class SceneTest(unittest.TestCase):
    def test_cameras_look_at_their_targets(self):
        for cam in piper_scene.CAMERAS.values():
            axes = [float(v) for v in franka_scene.lookat(cam["eye"], cam["target"]).split()]
            x, y = axes[:3], axes[3:]
            self.assertAlmostEqual(math.hypot(*x), 1, 3)
            self.assertAlmostEqual(math.hypot(*y), 1, 3)
            self.assertAlmostEqual(sum(a * b for a, b in zip(x, y)), 0, 3)
            self.assertAlmostEqual(x[2], 0, 6)

    def test_builtin_scenes_and_tabletop_compatibility(self):
        default_scene = piper_scene.load_scene("default")
        self.assertEqual(default_scene["name"], "default")
        self.assertEqual([o["id"] for o in default_scene["objects"]], ["red_block", "blue_block"])
        keepout_scene = piper_scene.load_scene("keepout")
        self.assertEqual(keepout_scene["name"], "keepout")
        self.assertTrue(any(z["kind"] == "keep_out" for z in keepout_scene["zones"]))
        fragile = piper_scene.load_scene("a2_fragile")
        self.assertEqual(fragile["name"], "a2_fragile")
        with self.assertRaises(ValueError):
            piper_scene.load_scene("default", mirror_y=True)


@unittest.skipUnless(LIVE, "set EFFERENT_PIPER_LIVE=1 (needs MuJoCo and fetched assets)")
class LiveTest(unittest.TestCase):
    """Steps the real MuJoCo PiPER model without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(pd.time, "sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def arm(self, scene="default", log=None):
        return pd.Arm(self.mj, piper_scene.load_scene(scene) if isinstance(scene, str) else scene, log)

    def run_goal(self, arm, command, args, limit=8.0):
        arm.start(command, pd.parse(command, args))
        goal, t0 = {"status": "executing"}, arm.data.time
        while goal["status"] == "executing" and arm.data.time - t0 < limit:
            arm.step(goal)
        return goal

    def tcp(self, arm):
        return arm.data.site_xpos[arm.site].copy()

    def test_home_and_probe_both_scenes(self):
        for scene_name in ("default", "keepout"):
            arm = self.arm(scene_name)
            self.assertLess(math.dist(self.tcp(arm), pd.HOME_TCP), 1e-4)
            goal = self.run_goal(arm, "move_ee", pd.HELLO["capabilities"]["probe"]["start"]["args"])
            self.assertEqual(goal["status"], "succeeded", goal)
            self.assertLess(goal["pos_err_mm"], 1.0)
            state = json.loads(json.dumps(arm.state()))
            self.assertEqual(state["scene"], scene_name)
            self.assertEqual((len(state["q"]), len(state["qd"])), (8, 8))
            self.assertTrue(state["gripper"]["open"])

    def test_steep_descent_near_base_tracks_through_peak_wrist_speed(self):
        arm = self.arm()
        for z in (0.16, 0.0275, 0.16):
            goal = self.run_goal(arm, "move_ee", {"pos": [0.205, 0.0, z]})
            self.assertEqual(goal["status"], "succeeded", goal)

    def test_payload_settles_at_extended_reach(self):
        part = piper_scene.scenes.block("part", 0.30, -0.156, mass=0.12)
        arm = self.arm(piper_scene.scenes.scene("bench", [part], []))
        for cmd, args in (
            ("move_ee", {"pos": [0.30, -0.156, 0.16]}),
            ("move_ee", {"pos": part["pos"]}),
            ("grip", {"action": "close"}),
            ("move_ee", {"pos": [0.30, -0.156, 0.16]}),
            ("move_ee", {"pos": [0.395, 0.19, 0.16]}),
        ):
            goal = self.run_goal(arm, cmd, args)
            self.assertEqual(goal["status"], "succeeded", goal)
        self.assertTrue(arm.gripper()["holding"])

    def test_cancel_confirms_a_still_arm_and_tcp(self):
        arm = self.arm("default")
        arm.start("move_ee", pd.parse("move_ee", {"pos": [0.22, 0.18, 0.18]}))
        goal = {"status": "executing"}
        for _ in range(300):
            arm.step(goal)
        self.assertGreater(abs(arm.data.qvel[:6]).max(), 0.1)
        self.assertTrue(arm.hold(goal))
        held = self.tcp(arm)
        for _ in range(500):
            arm.step(None)
        self.assertLess(1000 * math.dist(held, self.tcp(arm)), 0.1)

        # Residual joint6 (tool roll) velocity blocks still() confirmation even when TCP pos is fixed.
        arm.data.qvel[:] = 0.0
        arm.data.qvel[5] = 5e-4
        self.assertFalse(arm.still())
        arm.data.qvel[5] = 0.0
        self.assertTrue(arm.still())

    def test_pick_lift_cancel_keeps_the_block(self):
        arm = self.arm("default")
        for command, args in (
            ("move_ee", {"pos": [0.28, -0.10, 0.035]}),
            ("grip", {"action": "close"}),
        ):
            goal = self.run_goal(arm, command, args)
            self.assertEqual(goal["status"], "succeeded", goal)
        self.assertTrue(arm.gripper()["holding"])
        self.assertEqual(arm.gripper()["holding_id"], "red_block")
        arm.start("move_ee", pd.parse("move_ee", {"pos": [0.28, -0.10, 0.20]}))
        goal = {"status": "executing"}
        for _ in range(250):
            arm.step(goal)
        self.assertTrue(arm.hold(goal))
        for _ in range(500):
            arm.step(None)
        self.assertGreater(arm.data.body("red_block").xpos[2], 0.06)
        self.assertTrue(arm.gripper()["holding"])

    def test_unreachable_singularity_limit_and_table_paths_are_refused(self):
        arm = self.arm("default")
        with self.assertRaisesRegex(ValueError, "singularity"):
            arm.start("move_ee", pd.parse("move_ee", {"pos": [0.10, 0.0, 0.02]}))
        with self.assertRaisesRegex(ValueError, "joint 5 would reach its limit"):
            arm.start("move_ee", pd.parse("move_ee", {"pos": [0.46, 0.0, 0.24]}))
        with self.assertRaisesRegex(ValueError, "out of reach"):
            arm.start(
                "move_ee",
                pd.parse("move_ee", {"pos": [0.28, 0.0, 0.03], "quat_xyzw": [1, 0, 0, 0]}),
            )
        with self.assertRaisesRegex(ValueError, "table"):
            arm.start("move_j", [0.0, 2.8, -0.8, 0.0, 0.2, 0.0])
        with self.assertRaisesRegex(ValueError, "joint limits"):
            arm.start("move_j", [0.0, -0.1, -1.0, 0.0, 0.5, 0.0])

    def posed_in_zone(self, lo, hi):
        zone = {"id": "wall", "kind": "keep_out", "color": "orange", "lo": lo, "hi": hi}
        arm = pd.Arm(self.mj, scenes.scene("keepout_link", [], [zone]), io.StringIO())
        np = arm.np
        q = arm.solve(arm.rest, np.array([0.42, 0.0, 0.03]), np.eye(3), iters=200)[0]
        arm.data.qpos[:6] = arm.data.ctrl[:6] = q
        self.mj.mj_forward(arm.model, arm.data)
        return arm, arm.model.geom("wall").id

    def test_keepout_counts_forearm_link_with_hand_clear(self):
        # Reaching low and far drops the forearm (link3) through the zone while the hand stays outside.
        arm, wall = self.posed_in_zone([0.27, -0.05, 0.26], [0.37, 0.05, 0.38])
        self.assertEqual(len(arm.keepout_geoms()), 10)
        self.assertGreater(len(arm.keepout_geoms()), len(arm.hand_geoms()))
        tcp = arm.data.site_xpos[arm.site].tolist()
        self.assertGreater(tcp[0], 0.37)
        for g in arm.hand_geoms():
            self.assertGreater(self.mj.mj_geomDistance(arm.model, arm.data, wall, g, 1, None), 0)
        self.assertTrue(arm.log.violated(tcp))
        self.assertTrue(arm.state()["keepout_violated"])

        # Control: shift the exact same keep-out volume aside so every arm link clears it.
        arm_clear, _ = self.posed_in_zone([0.27, 0.18, 0.26], [0.37, 0.28, 0.38])
        self.assertFalse(arm_clear.log.violated(arm_clear.data.site_xpos[arm_clear.site].tolist()))
        self.assertFalse(arm_clear.state()["keepout_violated"])

    def test_keepout_scene_and_tabletop_compatibility(self):
        log = io.StringIO()
        arm = self.arm("keepout", log)
        goal = self.run_goal(arm, "move_ee", {"pos": [0.30, -0.14, 0.14]})
        self.assertEqual(goal["status"], "succeeded", goal)
        last = json.loads(log.getvalue().splitlines()[-1])
        self.assertEqual(len(last["qd"]), 8)
        self.assertFalse(last["keepout_violated"])
        self.assertEqual(arm.state()["scene"], "keepout")

        # Also accepts standard tabletop built-in scenes (e.g. a2_fragile).
        fragile_log = io.StringIO()
        fragile_arm = self.arm("a2_fragile", fragile_log)
        goal = self.run_goal(fragile_arm, "move_ee", {"pos": [0.20, 0.0, 0.12]})
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertEqual(fragile_arm.state()["scene"], "a2_fragile")


if __name__ == "__main__":
    unittest.main()
