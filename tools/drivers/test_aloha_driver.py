"""ALOHA 2 bimanual driver checks. Offline tests need neither MuJoCo nor meshes.

Set EFFERENT_ALOHA_LIVE=1 and run with the MuJoCo Python (docs/aloha-sim.md) to
step the real two-arm ViperX 300 6DOF model in both workcell scenes:
  python -m unittest tools.drivers.test_aloha_driver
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
from pathlib import Path
from unittest.mock import Mock, patch

from tools.drivers import aloha_mujoco_driver as ad
from tools.drivers import aloha_scene
from tools.drivers import fetch_aloha_assets as fetch
from tools.drivers import franka_scene

LIVE = os.environ.get("EFFERENT_ALOHA_LIVE") == "1"
HERE = Path(__file__).resolve().parent


class ParseTest(unittest.TestCase):
    def test_hello_declares_simulated_bimanual_aloha_with_recover(self):
        self.assertEqual(ad.HELLO["driver"], "mujoco-aloha")
        self.assertEqual(ad.HELLO["robot"], "aloha-2-vx300s-bimanual")
        self.assertEqual(ad.HELLO["deadman_ms"], 500)
        caps = ad.HELLO["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual(caps["probe"]["hold_pos"], "/left/tcp/pos")
        start = caps["probe"]["start"]
        self.assertEqual(
            ad.parse(start["command"], start["args"]),
            ("left", [-0.06, 0.12, 0.16], None),
        )

    def test_valid_bimanual_targets(self):
        self.assertEqual(ad.parse("grip", {"arm": "left", "action": "close"}), ("left", True))
        self.assertEqual(ad.parse("grip", {"arm": "right", "action": "open"}), ("right", False))
        arm, q = ad.parse("move_j", {"arm": "right", "q": [0, -0.3, 0.5, 0, 1.2, 0]})
        self.assertEqual((arm, len(q)), ("right", 6))
        arm, q = ad.parse("move_j", {"arm": "both", "q": [0.0] * 12})
        self.assertEqual((arm, len(q)), ("both", 12))
        arm, pos, quat = ad.parse("move_ee", {"arm": "right", "pos": [0.16, 0.05, 0.10], "yaw": 0.5})
        self.assertEqual((arm, pos), ("right", [0.16, 0.05, 0.10]))
        self.assertAlmostEqual(quat[0], math.cos(0.25), 6)
        self.assertAlmostEqual(quat[3], math.sin(0.25), 6)
        arm, pos, quat = ad.parse(
            "move_ee", {"arm": "left", "pos": [-0.18, 0.10, 0.12], "quat_xyzw": [0, 0, 1, 0]}
        )
        self.assertEqual((arm, pos, quat), ("left", [-0.18, 0.10, 0.12], [0.0, 0.0, 0.0, 1.0]))

    def test_invalid_targets_fail_closed(self):
        for command, args in (
            ("move_ee", None),
            ("move_ee", {}),
            ("move_ee", {"pos": [-0.2, 0.0, 0.12]}),  # missing arm
            ("move_ee", {"arm": "both", "pos": [-0.2, 0.0, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0]}),
            ("move_ee", {"arm": "left", "pos": [True, 0.0, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0, float("nan")]}),
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0, 0.12], "yaw": 0.1, "quat_xyzw": [0, 0, 0, 1]}),
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0, 0.12], "yaw": float("inf")}),
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0, 0.12], "quat_xyzw": [0, 0, 0, 2]}),
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0, 0.01]}),  # below the safety floor
            ("move_ee", {"arm": "left", "pos": [-0.40, 0.0, 0.12]}),  # beyond x lo (arm rails)
            ("move_ee", {"arm": "right", "pos": [0.2, -0.25, 0.12]}),  # towards the front frame
            ("move_ee", {"arm": "left", "pos": [-0.2, 0.0, 0.12], "speed": 1}),
            ("move_j", {"q": [0] * 6}),  # missing arm
            ("move_j", {"arm": "left", "q": [0] * 7}),
            ("move_j", {"arm": "both", "q": [0] * 6}),
            ("move_j", {"arm": "left", "q": [0] * 6, "extra": 1}),
            ("grip", {"action": "close"}),  # missing arm
            ("grip", {"arm": "both", "action": "close"}),
            ("grip", {"arm": "left", "action": "drop"}),
            ("drive", {}),
        ):
            with self.assertRaises(ValueError, msg=f"{command} {args}"):
                ad.parse(command, args)


class SimulationOnlyTest(unittest.TestCase):
    def test_no_hardware_transport_or_vendor_sdk_imports(self):
        for name in ("aloha_mujoco_driver.py", "aloha_scene.py", "fetch_aloha_assets.py"):
            source = (HERE / name).read_text(encoding="utf-8")
            imports = re.findall(r"^\s*(?:from|import)\s+([\w.]+)", source, re.M)
            for mod in imports:
                root = mod.split(".")[0]
                self.assertNotIn(
                    root,
                    {"socket", "serial", "can", "usb", "interbotix_xs_modules", "lerobot", "dynamixel_sdk"},
                    f"{name} imports {mod}",
                )


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.robot = Mock()
        self.robot.hold.return_value = True
        self.driver = ad.Driver(self.robot, deadman_ms=500)

    def request(self, op, **fields):
        return self.driver.handle({"op": op, **fields})

    def test_all_cameras_and_reject_unknown(self):
        for args in ({}, {"camera": "wrist"}, {"camera": "desk", "extra": 0}):
            self.assertIn("error", self.request("observe", what="image", args=args))
        for camera in ("desk", "studio", "overhead_cam", "worms_eye_cam", "wrist_cam_left",
                       "wrist_cam_right", "left_wrist", "right_wrist"):
            self.request("observe", what="image", args={"camera": camera})
            self.robot.renderer.update_scene.assert_called_with(self.robot.data, camera=camera)

    def test_unconfirmed_cancel_latches_fatal_and_refuses_recover(self):
        gid = self.request("start", command="move_ee", args={"arm": "left", "pos": [-0.1, 0.1, 0.14]})["goal_id"]
        self.robot.hold.return_value = False
        reply = self.request("cancel", goal_id=gid)
        self.assertEqual(reply["fault"], "fatal")
        self.assertEqual(self.request("alive")["fault"], "fatal")
        self.assertEqual(self.request("recover")["fault"], "fatal")
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")

    def test_recoverable_fault_clears_only_via_recover_after_confirmed_hold(self):
        self.assertEqual(self.request("recover"), {"ok": True})
        self.driver.trip("collision reflex: left wrist_link hit table", kind="recoverable")
        self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.assertEqual(
            self.request("start", command="grip", args={"arm": "left", "action": "close"})["fault"],
            "recoverable",
        )
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertEqual(self.request("alive"), {"ok": True})

    def test_deadman_latches_fatal_and_cannot_recover(self):
        gid = self.request("start", command="move_ee", args={"arm": "left", "pos": [-0.1, 0.1, 0.14]})["goal_id"]
        self.driver.last_rx = time.monotonic() - 1.0
        reply = self.request("alive")
        self.assertEqual(reply["fault"], "fatal")
        self.assertIn("deadman", reply["error"])
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")
        self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_busy_refuses_second_goal(self):
        self.request("start", command="move_ee", args={"arm": "left", "pos": [-0.1, 0.1, 0.14]})
        reply = self.request("start", command="grip", args={"arm": "right", "action": "close"})
        self.assertEqual(reply, {"error": "arms or grippers busy"})


class AssetAndSceneTest(unittest.TestCase):
    def test_manifest_is_pinned_and_licensed(self):
        self.assertRegex(fetch.COMMIT, r"^[0-9a-f]{40}$")
        self.assertEqual(fetch.SUBDIR, "aloha")
        for name in ("LICENSE", "aloha.xml", "scene.xml", "joint_position_actuators.xml"):
            self.assertIn(name, fetch.FILES)
        self.assertIn("Trossen Robotics", fetch.SOURCE)
        self.assertIn("BSD 3-Clause", fetch.SOURCE)
        for name, digest in fetch.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_missing_and_tampered_files_are_detected(self):
        data = b"aloha"
        files = {"LICENSE": hashlib.sha256(data).hexdigest(), "assets/vx300s_1_base.stl": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files):
            root = Path(tmp)
            self.assertEqual(fetch.missing(root), ["LICENSE", "assets/vx300s_1_base.stl"])
            (root / "LICENSE").write_bytes(data)
            (root / "assets").mkdir()
            (root / "assets/vx300s_1_base.stl").write_bytes(data)
            self.assertEqual(fetch.missing(root), ["assets/vx300s_1_base.stl"])

    def test_download_refuses_bad_hash_and_leaves_no_file(self):
        files = {"aloha.xml": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files), patch.object(
            fetch.urllib.request, "urlopen", return_value=io.BytesIO(b"corrupt")
        ):
            with self.assertRaises(ValueError):
                fetch.download(Path(tmp), "aloha.xml")
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_every_referenced_file_is_pinned(self):
        root = fetch.default_dir()
        if fetch.missing(root):
            self.skipTest("Menagerie ALOHA files not fetched")
        for xml in ("aloha.xml", "scene.xml"):
            files = set(re.findall(r'file="([^"]+)"', (root / xml).read_text()))
            assets = {f"assets/{f}" for f in files if not f.endswith(".xml")}
            self.assertTrue(assets)
            self.assertLessEqual(assets, set(fetch.FILES), xml)

    def test_two_scenes_and_cameras_are_valid(self):
        self.assertEqual(set(aloha_scene.SCENES), {"default", "bimanual_handover"})
        with self.assertRaises(ValueError):
            aloha_scene.load_scene("nonexistent")
        for scene in aloha_scene.SCENES.values():
            for obj in scene["objects"]:
                self.assertTrue(ad.BOX[0][0] <= obj["pos"][0] <= ad.BOX[0][1], obj["id"])
                self.assertTrue(ad.BOX[1][0] <= obj["pos"][1] <= ad.BOX[1][1], obj["id"])
        for cam in aloha_scene.CAMERAS.values():
            axes = [float(v) for v in franka_scene.lookat(cam["eye"], cam["target"]).split()]
            x, y = axes[:3], axes[3:]
            self.assertAlmostEqual(math.hypot(*x), 1.0, 3)
            self.assertAlmostEqual(math.hypot(*y), 1.0, 3)
            self.assertAlmostEqual(sum(a * b for a, b in zip(x, y)), 0.0, 3)
            self.assertAlmostEqual(x[2], 0.0, 6)


@unittest.skipUnless(LIVE, "set EFFERENT_ALOHA_LIVE=1 (needs MuJoCo and fetched ALOHA assets)")
class LiveAlohaTest(unittest.TestCase):
    """Steps the real Menagerie ALOHA 2 model without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(ad.bimanual.time, "sleep", lambda s: None)  # G1Robot.hold paces wall time
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def robot(self, scene="default", log=None):
        if isinstance(scene, str):
            scene = aloha_scene.load_scene(scene)
        return ad.AlohaRobot(self.mj, scene, log)

    def run_goal(self, robot, command, args, limit=8.0):
        robot.start(command, ad.parse(command, args))
        goal, t0 = {"status": "executing"}, robot.data.time
        while goal["status"] == "executing" and robot.data.time - t0 < limit:
            robot.step(goal)
        return goal

    def run_all(self, robot, sequence):
        for cmd, args in sequence:
            goal = self.run_goal(robot, cmd, args)
            self.assertEqual(goal["status"], "succeeded", (cmd, args, goal))

    def test_both_scenes_start_stable_at_home_with_open_grippers(self):
        for name in aloha_scene.SCENES:
            r = self.robot(name)
            for _ in range(100):
                r.step(None)
            st = json.loads(json.dumps(r.state()))
            self.assertEqual(st["scene"], name)
            self.assertEqual(len(st["q"]), 16)  # 12 arm joints + 4 finger joints
            self.assertEqual(len(st["qd"]), 16)
            self.assertLess(max(abs(v) for v in st["qd"]), 1e-3, name)
            for side in ad.ARMS:
                self.assertLess(math.dist(st[side]["tcp"]["pos"], ad.HOME_TCP[side]), 1e-3)
                self.assertTrue(st[side]["gripper"]["open"])
                self.assertEqual(len(st[side]["q"]), 8)

    def test_cancel_confirms_still_joints_and_zero_1s_drift(self):
        r = self.robot()
        r.start("move_ee", ad.parse("move_ee", ad.HELLO["capabilities"]["probe"]["start"]["args"]))
        goal = {"status": "executing"}
        for _ in range(250):
            r.step(goal)
        self.assertGreater(max(abs(v) for v in r.joint_speeds()), 0.08)
        self.assertTrue(r.hold(goal))
        self.assertTrue(r.still())
        held = {side: r.tcp(side)["pos"] for side in ad.ARMS}
        for _ in range(500):
            r.step(None)
        for side in ad.ARMS:
            self.assertLess(1000.0 * math.dist(held[side], r.tcp(side)["pos"]), 0.1, side)

    def test_pick_lift_cancel_keeps_payload_and_confirms_hold(self):
        r = self.robot()
        self.run_all(
            r,
            [
                ("move_ee", {"arm": "left", "pos": [-0.22, 0.12, 0.10]}),
                ("move_ee", {"arm": "left", "pos": [-0.22, 0.12, 0.025]}),
                ("grip", {"arm": "left", "action": "close"}),
            ],
        )
        self.assertTrue(r.measure_grip("left")["holding"])
        r.start("move_ee", ad.parse("move_ee", {"arm": "left", "pos": [-0.22, 0.12, 0.22]}))
        goal = {"status": "executing"}
        for _ in range(250):
            r.step(goal)
        self.assertTrue(r.hold(goal))
        self.assertTrue(r.still())
        held = r.tcp("left")["pos"]
        for _ in range(500):
            r.step(None)
        self.assertLess(1000.0 * math.dist(held, r.tcp("left")["pos"]), 0.1)
        self.assertGreater(r.data.body("left_block").xpos[2], 0.05)
        self.assertEqual(r.measure_grip("left")["holding_id"], "left_block")

    def test_short_move_at_measured_tcp_after_loaded_raise(self):
        block = aloha_scene.scenes.block("part", -0.18, -0.148, 0.0275, height=0.055)
        r = self.robot(aloha_scene.scenes.scene("bench", [block], []))
        above = {"arm": "left", "pos": [-0.18, -0.148, 0.18]}
        self.run_all(r, [
            ("move_ee", above),
            ("move_ee", {"arm": "left", "pos": block["pos"]}),
            ("grip", {"arm": "left", "action": "close"}),
            ("move_ee", above),
        ])
        for _ in range(15):
            r.step(None)
        pos = r.tcp("left")["pos"]
        self.run_all(r, [("move_ee", {"arm": "left", "pos": pos})])
        self.assertTrue(r.measure_grip("left")["holding"])

    def test_deadman_stops_live_motion_and_latches_fatal(self):
        r = self.robot()
        drv = ad.Driver(r, deadman_ms=200)
        gid = drv.handle({"op": "start", **ad.HELLO["capabilities"]["probe"]["start"]})["goal_id"]
        for _ in range(200):
            r.step(drv.active)
        drv.last_rx = time.monotonic() - 1.0
        reply = drv.handle({"op": "alive"})
        self.assertEqual(reply["fault"], "fatal")
        self.assertTrue(r.still())
        self.assertEqual(drv.handle({"op": "goal", "goal_id": gid})["status"], "aborted")
        self.assertEqual(drv.handle({"op": "recover"})["fault"], "fatal")

    def test_reject_reach_limits_table_own_base_and_other_arm(self):
        def rejects(robot, pattern, command, args):
            with self.assertRaisesRegex(ValueError, pattern, msg=f"{command} {args}"):
                robot.start(command, ad.parse(command, args))

        r = self.robot()
        rejects(r, "singularity|out of reach", "move_ee", {"arm": "left", "pos": [0.0, 0.30, 0.28]})
        rejects(r, "joint limits", "move_j", {"arm": "left", "q": [0, 3.0, 0, 0, 0, 0]})
        # Fingertips reach 15 mm below the TCP: inside the box, but through the table top.
        rejects(r, "table", "move_ee", {"arm": "left", "pos": [-0.22, 0.0, 0.015]})
        rejects(r, "table", "move_j", {"arm": "right", "q": [0, 1.0, 0.5, 0, 1.0, 0]})
        rejects(r, "own base", "move_j", {"arm": "left", "q": [0, -1.2, 1.55, 0, 2.2, 0]})
        # Nothing moved while planning failed.
        for side in ad.ARMS:
            self.assertLess(math.dist(r.tcp(side)["pos"], ad.HOME_TCP[side]), 1e-3)
        self.run_all(r, [("move_ee", {"arm": "left", "pos": [-0.04, 0.0, 0.16]})])
        rejects(r, "bimanual self-collision", "move_ee", {"arm": "right", "pos": [0.06, 0.0, 0.16]})
        rejects(r, "bimanual self-collision", "move_j", {"arm": "both", "q": [0.0] * 12})

    def test_default_bimanual_sorting_both_blocks_reach_their_bins(self):
        r = self.robot()
        for side, x in (("left", -0.22), ("right", 0.22)):
            self.run_all(
                r,
                [
                    ("move_ee", {"arm": side, "pos": [x, 0.12, 0.10]}),
                    ("move_ee", {"arm": side, "pos": [x, 0.12, 0.025]}),
                    ("grip", {"arm": side, "action": "close"}),
                    ("move_ee", {"arm": side, "pos": [x, 0.12, 0.12]}),
                    ("move_ee", {"arm": side, "pos": [x, -0.08, 0.12]}),
                    ("move_ee", {"arm": side, "pos": [x, -0.08, 0.03]}),
                    ("grip", {"arm": side, "action": "open"}),
                    ("move_ee", {"arm": side, "pos": ad.HOME_TCP[side]}),
                ],
            )
        for block, zone in (("left_block", "left_bin"), ("right_block", "right_bin")):
            z = next(z for z in r.scene["zones"] if z["id"] == zone)
            pos = r.data.body(block).xpos
            self.assertTrue(all(lo <= v <= hi for lo, v, hi in zip(z["lo"], pos, z["hi"])), (block, pos))

    def test_bimanual_handover_left_to_center_to_right(self):
        log = io.StringIO()
        r = self.robot("bimanual_handover", log)
        self.run_all(
            r,
            [
                ("move_ee", {"arm": "left", "pos": [-0.22, 0.10, 0.10]}),
                ("move_ee", {"arm": "left", "pos": [-0.22, 0.10, 0.025]}),
                ("grip", {"arm": "left", "action": "close"}),
                ("move_ee", {"arm": "left", "pos": [-0.22, 0.10, 0.12]}),
                ("move_ee", {"arm": "left", "pos": [0.0, 0.10, 0.12]}),
                ("move_ee", {"arm": "left", "pos": [0.0, 0.10, 0.03]}),
                ("grip", {"arm": "left", "action": "open"}),
                ("move_ee", {"arm": "left", "pos": [0.0, 0.10, 0.12]}),
                ("move_ee", {"arm": "left", "pos": ad.HOME_TCP["left"]}),
                ("move_ee", {"arm": "right", "pos": [0.0, 0.10, 0.12]}),
                ("move_ee", {"arm": "right", "pos": [0.0, 0.10, 0.025]}),
                ("grip", {"arm": "right", "action": "close"}),
                ("move_ee", {"arm": "right", "pos": [0.0, 0.10, 0.12]}),
                ("move_ee", {"arm": "right", "pos": [0.22, 0.10, 0.12]}),
                ("move_ee", {"arm": "right", "pos": [0.22, 0.10, 0.03]}),
                ("grip", {"arm": "right", "action": "open"}),
                ("move_ee", {"arm": "right", "pos": ad.HOME_TCP["right"]}),
            ],
        )
        pos = r.data.body("parcel").xpos
        self.assertTrue(0.17 <= pos[0] <= 0.27 and 0.05 <= pos[1] <= 0.15, pos)
        records = [json.loads(line) for line in log.getvalue().splitlines()]
        held_by = {r["left"]["gripper"]["holding_id"] for r in records} | {
            r["right"]["gripper"]["holding_id"] for r in records
        }
        self.assertIn("parcel", held_by)
        self.assertTrue(any(e["id"] == "parcel" for rec in records for e in rec["release_events"]))
        self.assertFalse(any(rec["keepout_violated"] for rec in records))

    def test_keepout_covers_every_link_forearm_counterexample_and_control(self):
        r = self.robot()
        kept = set(r.keepout_geoms())
        m = r.model
        collidable = {int(m.geom_bodyid[g]) for g in range(m.ngeom) if m.geom_contype[g]}
        for side in ad.ARMS:
            for name in (*aloha_scene.link_names(side), *aloha_scene.finger_names(side)):
                bid = m.body(name).id
                owned = {g for g in range(m.ngeom) if m.geom_bodyid[g] == bid and m.geom_contype[g]}
                self.assertLessEqual(owned, kept, name)
                if name.endswith("gripper_link"):  # wrist_rotate output: no geometry of its own
                    continue
                self.assertIn(bid, collidable, name)
                self.assertTrue(owned, f"missing {name}")

        def zone_scene(name, centre, half=0.03):
            scene = aloha_scene.load_scene("default")
            lo = [c - half for c in centre]
            hi = [c + half for c in centre]
            scene["zones"] = [{"id": name, "kind": "keep_out", "color": "orange", "lo": lo, "hi": hi}]
            return scene, lo, hi

        # Counterexample: a box around each upper forearm, well away from both grippers.
        for side in ad.ARMS:
            centre = r.data.body(f"{side}/upper_forearm_link").xpos.tolist()
            scene, lo, hi = zone_scene("forearm_zone", centre)
            hit = self.robot(scene, io.StringIO())
            zone = hit.model.geom("forearm_zone").id
            for g in hit.hand_geoms():
                self.assertGreater(self.mj.mj_geomDistance(hit.model, hit.data, zone, g, 1.0, None), 0.0)
            for s in ad.ARMS:
                tcp = hit.tcp(s)["pos"]
                self.assertFalse(all(a <= x <= b for a, x, b in zip(lo, tcp, hi)))
            self.assertTrue(hit.log.violated(), side)

        # Control: the same box moved onto the empty front of the bench is clear.
        scene, _, _ = zone_scene("front_zone", [0.0, -0.15, 0.05])
        self.assertFalse(self.robot(scene, io.StringIO()).log.violated())


if __name__ == "__main__":
    unittest.main()
