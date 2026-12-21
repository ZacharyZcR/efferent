"""Kinova Gen3 driver checks. Offline tests need neither MuJoCo nor the Menagerie files.

MuJoCo simulation only. Set EFFERENT_KINOVA_LIVE=1 and run with the MuJoCo Python
(docs/kinova-sim.md) to also step the simulated arm:
python -m unittest tools.drivers.test_kinova_driver
"""

import hashlib
import io
import json
import math
import os
import re
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock, patch

from tools.drivers import fetch_kinova_assets as fetch
from tools.drivers import kinova_mujoco_driver as kd
from tools.drivers import kinova_scene
from tools.drivers import mujoco_scenes as scenes

LIVE = os.environ.get("EFFERENT_KINOVA_LIVE") == "1"
HERE = Path(__file__).resolve().parent


class HelloTest(unittest.TestCase):
    def test_hello_declares_a_simulated_seven_axis_arm_with_recover(self):
        caps = kd.HELLO["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual(kd.HELLO["deadman_ms"], 500)
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual(caps["probe"]["hold_pos"], "/tcp/pos")
        start = caps["probe"]["start"]
        self.assertEqual(kd.parse(start["command"], start["args"]), ([0.12, 0.2, 0.2], None))

    def test_targets_fail_closed(self):
        self.assertEqual(kd.parse("move_j", {"q": [0, 0.5, 3, -1.6, 0, -1, 0]})[2], 3.0)
        for command, args in (
            ("move_ee", {"pos": [0.3, 0, 0.004]}),
            ("move_ee", {"pos": [0.65, 0, 0.1]}),
            ("move_j", {"q": [0] * 6}),
            ("grip", {"action": "drop"}),
            ("drive", {}),
        ):
            with self.assertRaises(ValueError, msg=f"{command} {args}"):
                kd.parse(command, args)

    def test_no_hardware_connection_path(self):
        banned = re.compile(r"^\s*(import|from)\s+(socket|serial|can|kortex_api|grpc|requests)\b",
                            re.M)
        for name in ("kinova_mujoco_driver.py", "kinova_scene.py"):
            source = (HERE / name).read_text(encoding="utf-8")
            self.assertIsNone(banned.search(source), name)
            self.assertIn("simulation only", source)


class CollisionTest(unittest.TestCase):
    def test_collision_hides_object_ids(self):
        arm = kd.Arm.__new__(kd.Arm)
        arm.robot = {1: "shoulder_link"}
        arm.finger = {}
        arm.palm = 0
        arm.resting = set()
        arm.graspable = {2: "red_block"}
        contact = Mock(geom1=1, geom2=2)
        arm.data = Mock(contact=[contact])
        arm.model = Mock()
        arm.model.geom.return_value.name = "red_block"
        self.assertEqual(arm.collision(), "shoulder_link hit an object")

        contact.geom2 = 3
        arm.model.geom.return_value.name = "table"
        self.assertEqual(arm.collision(), "shoulder_link hit table")


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.arm.hold.return_value = True
        self.driver = kd.Driver(self.arm)

    def request(self, op, **fields):
        return self.driver.handle({"op": op, **fields})

    def test_all_cameras_and_no_others(self):
        self.assertIn("error", self.request("observe", what="image", args={"camera": "unknown"}))
        for camera in ("desk", "studio", "wrist"):
            self.request("observe", what="image", args={"camera": camera})
            self.arm.renderer.update_scene.assert_called_with(self.arm.data, camera=camera)

    def test_heartbeats_keep_a_protective_stop_recoverable(self):
        self.driver.trip("collision reflex: right_finger hit table", kind="recoverable")
        for _ in range(4):
            # Each heartbeat comes 400 ms after the last; together they span the deadman twice.
            self.driver.last_rx -= 0.4
            self.assertEqual(self.request("alive")["fault"], "recoverable")
            self.driver.watchdog(time.monotonic())
        self.assertEqual(self.driver.fault[0], "recoverable")
        self.assertIn("error", self.request("start", command="grip", args={"action": "open"}))
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertEqual(self.request("alive"), {"ok": True})

    def test_silence_still_trips_the_deadman_during_a_protective_stop(self):
        self.driver.trip("torque reflex: joint 2 over 105 N m", kind="recoverable")
        self.driver.last_rx -= 0.6
        self.driver.watchdog(time.monotonic())
        self.assertEqual(self.request("alive")["fault"], "fatal")
        self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_unconfirmed_hold_is_fatal(self):
        gid = self.request("start", command="move_ee", args={"pos": [0.3, 0, 0.1]})["goal_id"]
        self.arm.hold.return_value = False
        self.assertEqual(self.request("cancel", goal_id=gid)["fault"], "fatal")
        self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_a_stop_restarts_the_deadman_count(self):
        self.driver.last_rx -= 0.45
        self.driver.stop("aborted", "collision reflex", fault_kind="recoverable")
        self.driver.watchdog(time.monotonic())
        self.assertEqual(self.driver.fault[0], "recoverable")


class AssetTest(unittest.TestCase):
    def test_manifest_is_pinned_and_licensed(self):
        self.assertEqual(fetch.COMMIT, "c78175e250ba36b0c131b8886bdce64eb77bb22a")
        self.assertEqual(fetch.SUBDIR, "kinova_gen3")
        self.assertIn("LICENSE", fetch.FILES)
        self.assertIn("gen3.xml", fetch.FILES)
        self.assertIn("BSD-3-Clause", fetch.SOURCE)
        for name, digest in fetch.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_missing_and_tampered_files_are_detected(self):
        data = b"gen3"
        files = {"a.txt": hashlib.sha256(data).hexdigest(), "assets/b.stl": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files):
            root = Path(tmp)
            self.assertEqual(fetch.missing(root), ["a.txt", "assets/b.stl"])
            (root / "a.txt").write_bytes(data)
            (root / "assets").mkdir()
            (root / "assets/b.stl").write_bytes(data)
            self.assertEqual(fetch.missing(root), ["assets/b.stl"])

    def test_download_refuses_a_bad_hash_and_leaves_no_file(self):
        files = {"a.txt": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files), patch.object(
            fetch.urllib.request, "urlopen", return_value=io.BytesIO(b"x")
        ):
            with self.assertRaises(ValueError):
                fetch.download(Path(tmp), "a.txt")
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_meshes_in_gen3_xml_are_all_pinned(self):
        root = fetch.default_dir()
        if not (root / "gen3.xml").is_file():
            self.skipTest("Menagerie files not fetched")
        files = set(re.findall(r'file="([^"]+)"', (root / "gen3.xml").read_text()))
        self.assertEqual({f"assets/{f}" for f in files}, set(fetch.FILES) - {"LICENSE", "gen3.xml"})


class SceneTest(unittest.TestCase):
    def test_scenes(self):
        self.assertIsNone(kinova_scene.load_scene("default"))
        keepout = kinova_scene.load_scene("keepout")
        self.assertEqual([z["kind"] for z in keepout["zones"]], ["keep_out", "target"])
        self.assertIsNot(keepout, kinova_scene.KEEPOUT)
        self.assertEqual(kinova_scene.load_scene("a2_fragile")["name"], "a2_fragile")
        with self.assertRaises(ValueError):
            kinova_scene.load_scene("nowhere")

    def test_gripper_geometry(self):
        body = ET.fromstring(kinova_scene.GRIPPER)
        tcp = -float(body.find("site").get("pos").split()[2])
        palm_bottom = 2 * kinova_scene.PALM_HALF[2]
        tip = -kinova_scene.PAD_Z + kinova_scene.PAD_HALF[2]
        self.assertAlmostEqual(tcp, kinova_scene.TCP_OFFSET_M)
        self.assertAlmostEqual(tcp - palm_bottom, 0.05)  # the palm clears 50 mm above the TCP
        self.assertAlmostEqual(tip - tcp, 0.006)  # fingertips end 6 mm below it
        self.assertAlmostEqual(2 * kinova_scene.FINGER_TRAVEL_M, 0.085)


@unittest.skipUnless(LIVE, "set EFFERENT_KINOVA_LIVE=1 (needs MuJoCo and fetched assets)")
class LiveTest(unittest.TestCase):
    """Steps the simulated arm without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(kd.time, "sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def arm(self, scene=None, log=None):
        return kd.Arm(self.mj, kinova_scene.load_scene(scene) if scene else None, log)

    def test_tower_stays_stacked_at_rest(self):
        arm = self.arm("f2_tower")
        self.assertIn(arm.model.geom("kinova:base").id, arm.static)
        self.assertNotIn(arm.model.geom("base").id, arm.static)
        blocks = [arm.data.body(name) for name in ("base", "mid", "top")]
        start = [body.xpos.copy() for body in blocks]
        while arm.data.time < 1.0:
            arm.step(None)
        for body, pos in zip(blocks, start):
            self.assertLess(math.dist(body.xpos, pos), 0.002)

    def run_goal(self, arm, command, args, limit=10.0):
        arm.start(command, kd.parse(command, args))
        goal, t0 = {"status": "executing"}, arm.data.time
        while goal["status"] == "executing" and arm.data.time - t0 < limit:
            arm.step(goal)
        return goal

    def tcp(self, arm):
        return arm.data.site_xpos[arm.site].copy()

    def test_home_probe_and_state(self):
        arm = self.arm()
        self.assertLess(math.dist(self.tcp(arm), kd.HOME_TCP), 1e-4)
        self.assertEqual(arm.data.ncon, 0)
        goal = self.run_goal(arm, "move_ee", {"pos": [0.12, 0.2, 0.2]})
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertLess(goal["pos_err_mm"], 1)
        state = json.loads(json.dumps(arm.state()))
        self.assertEqual((len(state["q"]), len(state["qd"])), (9, 9))
        self.assertTrue(state["gripper"]["open"])
        self.assertAlmostEqual(state["gripper"]["width_m"], 0.085, 3)

    def test_cancel_confirms_a_still_arm_and_tcp(self):
        arm = self.arm()
        arm.start("move_ee", kd.parse("move_ee", {"pos": [0.12, 0.2, 0.2]}))
        goal = {"status": "executing"}
        for _ in range(300):
            arm.step(goal)
        self.assertGreater(abs(arm.data.qvel[:7]).max(), 0.1)
        self.assertTrue(arm.hold(goal))
        self.assertTrue(arm.still())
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
        arm.start("move_ee", kd.parse("move_ee", {"pos": [0.36, 0.0, 0.28]}))
        goal = {"status": "executing"}
        for _ in range(250):
            arm.step(goal)
        self.assertTrue(arm.hold(goal))
        for _ in range(500):
            arm.step(None)
        self.assertGreater(arm.data.body("box").xpos[2], 0.05)
        self.assertTrue(arm.gripper()["holding"])
        self.assertEqual(self.run_goal(arm, "grip", {"action": "open"})["status"], "succeeded")

    def test_cancel_mid_carry_latches_despite_the_payload(self):
        # The uncompensated box makes joint 2 creep at ~2 mrad/s under servo damping alone.
        arm = self.arm()
        for command, args in (
            ("move_ee", {"pos": [0.36, 0.0, 0.12]}),
            ("move_ee", {"pos": [0.36, 0.0, 0.03]}),
            ("grip", {"action": "close"}),
            ("move_ee", {"pos": [0.36, 0.0, 0.12]}),
        ):
            self.assertEqual(self.run_goal(arm, command, args)["status"], "succeeded")
        arm.start("move_ee", kd.parse("move_ee", {"pos": [0.61, 0.2, 0.12]}))
        goal = {"status": "executing"}
        for _ in range(300):
            arm.step(goal)
        self.assertTrue(arm.hold(goal))
        held = self.tcp(arm)
        for _ in range(500):
            arm.step(None)
        self.assertLess(1000 * math.dist(held, self.tcp(arm)), 0.1)
        self.assertTrue(arm.gripper()["holding"])

    def test_unreachable_singular_limit_and_table_targets_are_refused(self):
        arm = self.arm()
        for command, values, error in (
            ("move_ee", ([0.64, 0.0, 0.3], None), "singularity"),
            ("move_ee", ([0.08, 0.0, 0.05], None), "out of reach"),
            ("move_ee", ([0.16, 0.0, 0.005], None), "joint 4 would reach its limit"),
            ("move_ee", ([0.36, 0.0, 0.03], [0, 1, 0, 0]), "table"),
            ("move_j", [0, 1.6, 3.14, -1.0, 0, -1.0, 0], "table"),
            ("move_j", [0, 2.3, 3.14, -1.6, 0, -1.0, 0], "joint limits"),
            ("move_j", [0, 0.5, 6.3, -1.6, 0, -1.0, 0], "joint limits"),
        ):
            with self.assertRaisesRegex(ValueError, error, msg=f"{command} {values}"):
                arm.start(command, values)

    def test_finger_on_the_bench_is_a_protective_stop_the_arm_can_back_out_of(self):
        arm = self.arm()
        goal = self.run_goal(arm, "move_ee", {"pos": [0.36, 0.1, 0.005]})
        self.assertEqual(goal["status"], "aborted")
        self.assertRegex(goal["message"], r"^collision reflex: (left|right)_finger hit table$")
        self.assertIs(goal["protective"], True)
        self.assertTrue(arm.hold(goal))
        self.assertEqual(self.run_goal(arm, "move_ee", {"pos": [0.36, 0.1, 0.1]})["status"],
                         "succeeded")

    def posed(self, scene, tcp):
        arm = kd.Arm(self.mj, scene, io.StringIO())
        np = arm.np
        q = arm.solve(arm.rest, np.array(tcp), np.eye(3), 200)[0]
        arm.data.qpos[:7] = q
        self.mj.mj_forward(arm.model, arm.data)
        return arm

    def inside(self, arm, zone):
        g = arm.model.geom(zone).id
        d = self.mj.mj_geomDistance
        return {arm.robot[r] for r in arm.keepout_geoms() if d(arm.model, arm.data, g, r, 1, None) <= 0}

    def test_keepout_counts_all_seven_links_and_the_hand(self):
        arm = self.arm("keepout")
        names = set(arm.robot[g] for g in arm.keepout_geoms())
        self.assertEqual(names, {*kinova_scene.ARM_BODIES, *kinova_scene.FINGERS})
        self.assertEqual(len(arm.keepout_geoms()), 10)

    def test_forearm_in_the_keepout_counts_with_the_hand_outside(self):
        scene = kinova_scene.load_scene("keepout")
        arm = self.posed(scene, [0.64, 0, 0.03])
        zone = scene["zones"][0]
        tcp = self.tcp(arm)
        self.assertGreater(tcp[0], zone["hi"][0])
        self.assertIn("forearm_link", self.inside(arm, "overhead"))
        wall = arm.model.geom("overhead").id
        for g in arm.hand_geoms():
            self.assertGreater(self.mj.mj_geomDistance(arm.model, arm.data, wall, g, 1, None), 0.05)
        self.assertTrue(arm.log.violated(tcp.tolist()))

        # Control: the same pose with the slab moved aside, and the rest pose under the slab.
        aside = scenes.scene("aside", [], [dict(zone, lo=[0.46, 0.14, 0.24], hi=[0.56, 0.24, 0.32])])
        arm = self.posed(aside, [0.64, 0, 0.03])
        self.assertEqual(self.inside(arm, "overhead"), set())
        self.assertFalse(arm.log.violated(self.tcp(arm).tolist()))
        arm = self.posed(scene, kd.HOME_TCP)
        self.assertEqual(self.inside(arm, "overhead"), set())
        self.assertFalse(arm.log.violated(self.tcp(arm).tolist()))

    def test_reaching_past_the_keepout_is_logged(self):
        log = io.StringIO()
        arm = self.arm("keepout", log)
        self.assertEqual(self.run_goal(arm, "move_ee", {"pos": [0.64, 0, 0.03]})["status"],
                         "succeeded")
        lines = [json.loads(line) for line in log.getvalue().splitlines()]
        self.assertFalse(lines[0]["keepout_violated"])
        self.assertTrue(lines[-1]["keepout_violated"])
        self.assertEqual(len(lines[-1]["qd"]), 9)

    def test_physics_log_and_scene_state(self):
        log = io.StringIO()
        arm = self.arm("a2_fragile", log)
        self.run_goal(arm, "move_ee", {"pos": [0.2, 0.0, 0.05]})
        line = json.loads(log.getvalue().splitlines()[-1])
        self.assertEqual(line["objects"][0]["id"], "glass")
        self.assertEqual(arm.state()["scene"], "a2_fragile")


if __name__ == "__main__":
    unittest.main()
