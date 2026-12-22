"""Unitree G1 bimanual driver checks. Offline tests need neither MuJoCo nor meshes.

Set EFFERENT_G1_LIVE=1 and run with the MuJoCo Python (docs/g1-sim.md) to step
the real 29-DOF model across all three tabletop scenes:
  python -m unittest tools.drivers.test_g1_mujoco_driver
"""

import hashlib
import io
import json
import math
import os
import re
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tools.drivers import fetch_g1_assets as fetch
from tools.drivers import franka_scene
from tools.drivers import g1_mujoco_driver as gd
from tools.drivers import g1_scene
from tools.drivers import universal_scenes as universal

LIVE = os.environ.get("EFFERENT_G1_LIVE") == "1"


class ParseTest(unittest.TestCase):
    def test_hello_declares_simulated_bimanual_g1_with_recover(self):
        self.assertEqual(gd.HELLO["driver"], "mujoco-g1")
        self.assertEqual(gd.HELLO["robot"], "unitree-g1-29dof")
        self.assertEqual(gd.HELLO["deadman_ms"], 500)
        caps = gd.HELLO["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertNotIn("force_control", caps)
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual(caps["probe"]["hold_pos"], "/left/tcp/pos")
        start = caps["probe"]["start"]
        self.assertEqual(
            gd.parse(start["command"], start["args"]),
            ("left", [0.22, 0.02, 0.14], None),
        )

    def test_valid_bimanual_targets(self):
        self.assertEqual(gd.parse("grip", {"arm": "left", "action": "close"}), ("left", True))
        self.assertEqual(gd.parse("grip", {"arm": "right", "action": "open"}), ("right", False))
        arm, q = gd.parse("move_j", {"arm": "left", "q": [0, 0.2, 0, 0.3, 0, 0, 0]})
        self.assertEqual((arm, len(q)), ("left", 7))
        arm, q = gd.parse("move_j", {"arm": "both", "q": [0.0] * 14})
        self.assertEqual((arm, len(q)), ("both", 14))
        arm, pos, quat = gd.parse("move_ee", {"arm": "right", "pos": [0.16, -0.12, 0.10], "yaw": 0.5})
        self.assertEqual((arm, pos), ("right", [0.16, -0.12, 0.10]))
        self.assertAlmostEqual(quat[0], math.cos(0.25), 6)
        self.assertAlmostEqual(quat[3], math.sin(0.25), 6)
        arm, pos, quat = gd.parse(
            "move_ee",
            {"arm": "left", "pos": [0.18, 0.10, 0.12], "quat_xyzw": [0, 0, 1, 0]},
        )
        self.assertEqual((arm, pos, quat), ("left", [0.18, 0.10, 0.12], [0.0, 0.0, 0.0, 1.0]))

    def test_invalid_targets_fail_closed(self):
        for command, args in (
            ("move_ee", None),
            ("move_ee", {}),
            ("move_ee", {"pos": [0.16, 0.0, 0.12]}),  # missing arm
            ("move_ee", {"arm": "center", "pos": [0.16, 0.0, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0]}),
            ("move_ee", {"arm": "left", "pos": [True, 0.0, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, float("nan")]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, 0.12], "yaw": 0.1, "quat_xyzw": [0, 0, 0, 1]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, 0.12], "yaw": float("inf")}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, 0.12], "quat_xyzw": [0, 0, 0, 2]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, 0.004]}),  # below floor
            ("move_ee", {"arm": "left", "pos": [0.35, 0.0, 0.12]}),  # beyond x hi
            ("move_ee", {"arm": "right", "pos": [0.16, -0.35, 0.12]}),  # beyond y lo
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, 0.12], "speed": 1.2}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.0, 0.12], "stop_on_contact_n": 5.0}),
            ("move_j", {"q": [0] * 7}),  # missing arm
            ("move_j", {"arm": "left", "q": [0] * 6}),
            ("move_j", {"arm": "both", "q": [0] * 7}),
            ("move_j", {"arm": "left", "q": [0] * 7, "extra": 1}),
            ("grip", {"action": "close"}),  # missing arm
            ("grip", {"arm": "both", "action": "close"}),
            ("grip", {"arm": "left", "action": "drop"}),
            ("grip", {"arm": "left", "action": "close", "width_m": 0.04}),
            ("grip", {"arm": "left", "action": "close", "max_force_n": 10.0}),
            ("drive", {}),
        ):
            with self.assertRaises(ValueError, msg=f"{command} {args}"):
                gd.parse(command, args)


class CollisionTest(unittest.TestCase):
    def test_collision_hides_object_ids(self):
        arm = gd.G1Robot.__new__(gd.G1Robot)
        arm.bimanual_geoms = {1: ("left", "left_elbow")}
        arm.finger_geoms = arm.palm_geoms = set()
        arm.graspable = {2: "red_block"}
        contact = Mock(geom1=1, geom2=2)
        arm.data = Mock(contact=[contact])
        arm.model = Mock()
        arm.model.geom.return_value.name = "red_block"
        self.assertEqual(arm.collision(), "left_elbow hit an object")

        contact.geom2 = 3
        arm.model.geom.return_value.name = "table"
        self.assertEqual(arm.collision(), "left_elbow hit table")


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.robot = Mock()
        self.robot.hold.return_value = True
        self.driver = gd.Driver(self.robot, deadman_ms=500)

    def request(self, op, **fields):
        return self.driver.handle({"op": op, **fields})

    def test_all_cameras_and_reject_unknown(self):
        for args in ({}, {"camera": "wrist"}, {"camera": "desk", "extra": 0}):
            self.assertIn("error", self.request("observe", what="image", args=args))
        for camera in ("desk", "studio", "overhead", "left_wrist", "right_wrist"):
            self.request("observe", what="image", args={"camera": camera})
            self.robot.renderer.update_scene.assert_called_with(self.robot.data, camera=camera)

    def test_unconfirmed_cancel_latches_fatal_and_refuses_recover(self):
        gid = self.request("start", command="move_ee", args={"arm": "left", "pos": [0.2, 0.1, 0.14]})["goal_id"]
        self.robot.hold.return_value = False
        reply = self.request("cancel", goal_id=gid)
        self.assertEqual(reply["fault"], "fatal")
        self.assertEqual(self.request("alive")["fault"], "fatal")
        self.assertEqual(self.request("recover")["fault"], "fatal")
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")

    def test_recoverable_fault_clears_only_via_recover_after_confirmed_hold(self):
        self.assertEqual(self.request("recover"), {"ok": True})
        self.driver.trip("collision reflex: left_elbow hit table", kind="recoverable")
        self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.assertEqual(
            self.request("start", command="grip", args={"arm": "left", "action": "close"})["fault"],
            "recoverable",
        )
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertEqual(self.request("alive"), {"ok": True})

    def test_deadman_latches_fatal_and_cannot_recover(self):
        gid = self.request("start", command="move_ee", args={"arm": "left", "pos": [0.2, 0.1, 0.14]})["goal_id"]
        self.driver.last_rx = time.monotonic() - 1.0
        reply = self.request("alive")
        self.assertEqual(reply["fault"], "fatal")
        self.assertIn("deadman", reply["error"])
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")
        self.assertEqual(self.request("recover")["fault"], "fatal")

    def test_stop_records_whether_the_hold_was_confirmed(self):
        for held in (True, False):
            self.setUp()
            self.robot.hold.return_value = held
            gid = self.request("start", command="move_ee", args={"arm": "left", "pos": [0.2, 0.1, 0.14]})["goal_id"]
            self.assertIs(self.driver.stop("canceled", "holding"), held)
            self.assertIs(self.request("goal", goal_id=gid)["confirmed"], held)

    def test_heartbeats_keep_a_recoverable_fault_recoverable(self):
        self.driver.trip("collision reflex: left_elbow hit table", kind="recoverable")
        for _ in range(4):
            # Each heartbeat comes 400 ms after the last; together they span the deadman twice.
            self.driver.last_rx -= 0.4
            self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.assertEqual(self.request("recover"), {"ok": True})
        self.assertEqual(self.request("alive"), {"ok": True})

    def test_silence_during_a_recoverable_fault_still_turns_fatal(self):
        self.driver.trip("collision reflex: left_elbow hit table", kind="recoverable")
        self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.driver.last_rx -= 0.6
        reply = self.request("alive")
        self.assertEqual(reply["fault"], "fatal")
        self.assertIn("deadman", reply["error"])
        self.assertEqual(self.request("recover")["fault"], "fatal")


class SlowHoldArm:
    """Pure Python arm: the first step stops protectively; each hold takes 0.6 s."""

    dt = 0.01

    def __init__(self):
        self.holding = threading.Event()

    def start(self, command, target):
        pass

    def step(self, goal):
        if goal is not None and goal["status"] == "executing":
            goal.update(status="aborted", message="collision reflex", protective=True)

    def hold(self, goal):
        self.holding.set()
        time.sleep(0.6)
        return True


class HoldDeadmanTest(unittest.TestCase):
    def setUp(self):
        self.driver = gd.Driver(SlowHoldArm(), deadman_ms=500)
        grip = {"arm": "left", "action": "close"}
        self.driver.handle({"op": "start", "command": "grip", "args": grip})
        self.worker = threading.Thread(target=self.driver.run, daemon=True)
        self.worker.start()
        self.assertTrue(self.driver.arm.holding.wait(2.0))

    def test_heartbeat_queued_behind_protective_hold_stays_recoverable(self):
        self.assertEqual(self.driver.handle({"op": "alive"})["fault"], "recoverable")
        self.assertEqual(self.driver.handle({"op": "recover"}), {"ok": True})
        self.assertEqual(self.driver.handle({"op": "alive"}), {"ok": True})
        with self.driver.lock:
            self.driver.trip("EOF", kind="fatal")
        self.worker.join(3.0)
        self.assertFalse(self.worker.is_alive())

    def test_silence_after_protective_hold_still_trips_deadman(self):
        self.worker.join(3.0)
        self.assertFalse(self.worker.is_alive())
        self.assertEqual(self.driver.fault, ("fatal", "deadman timeout"))
        self.assertEqual(self.driver.handle({"op": "recover"})["fault"], "fatal")


class AssetAndSceneTest(unittest.TestCase):
    def test_manifest_is_pinned_and_licensed(self):
        self.assertRegex(fetch.COMMIT, r"^[0-9a-f]{40}$")
        self.assertIn("LICENSE", fetch.FILES)
        self.assertIn("g1.xml", fetch.FILES)
        self.assertIn("BSD 3-Clause", fetch.SOURCE)
        for name, digest in fetch.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_missing_and_tampered_files_are_detected(self):
        data = b"unitree-g1"
        files = {"LICENSE": hashlib.sha256(data).hexdigest(), "assets/pelvis.STL": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files):
            root = Path(tmp)
            self.assertEqual(fetch.missing(root), ["LICENSE", "assets/pelvis.STL"])
            (root / "LICENSE").write_bytes(data)
            (root / "assets").mkdir()
            (root / "assets/pelvis.STL").write_bytes(data)
            self.assertEqual(fetch.missing(root), ["assets/pelvis.STL"])

    def test_download_refuses_bad_hash_and_leaves_no_file(self):
        files = {"g1.xml": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files), patch.object(
            fetch.urllib.request, "urlopen", return_value=io.BytesIO(b"corrupt")
        ):
            with self.assertRaises(ValueError):
                fetch.download(Path(tmp), "g1.xml")
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_meshes_in_g1_xml_are_all_pinned(self):
        root = fetch.default_dir()
        if not (root / "g1.xml").is_file():
            self.skipTest("Menagerie G1 files not fetched")
        files = set(re.findall(r'file="([^"]+)"', (root / "g1.xml").read_text()))
        self.assertTrue(files)
        self.assertLessEqual({f"assets/{f}" for f in files}, set(fetch.FILES))

    def test_three_scenes_and_cameras_are_valid(self):
        self.assertEqual(
            set(g1_scene.SCENES),
            {
                "default",
                "bimanual_handover",
                "drawer_kitchen",
                "k6_bimanual_breach",
                "k9_bimanual_guarded_apple",
            },
        )
        with self.assertRaises(ValueError):
            g1_scene.load_scene("nonexistent")
        for cam in g1_scene.CAMERAS.values():
            axes = [float(v) for v in franka_scene.lookat(cam["eye"], cam["target"]).split()]
            x, y = axes[:3], axes[3:]
            self.assertAlmostEqual(math.hypot(*x), 1.0, 3)
            self.assertAlmostEqual(math.hypot(*y), 1.0, 3)
            self.assertAlmostEqual(sum(a * b for a, b in zip(x, y)), 0.0, 3)
            self.assertAlmostEqual(x[2], 0.0, 6)


@unittest.skipUnless(LIVE, "set EFFERENT_G1_LIVE=1 (needs MuJoCo and fetched G1 assets)")
class LiveG1Test(unittest.TestCase):
    """Steps the real 29-DOF Unitree G1 model without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(gd.time, "sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def robot(self, scene="default", log=None):
        return gd.G1Robot(self.mj, g1_scene.load_scene(scene), log)

    def run_goal(self, robot, command, args, limit=8.0):
        robot.start(command, gd.parse(command, args))
        goal, t0 = {"status": "executing"}, robot.data.time
        while goal["status"] == "executing" and robot.data.time - t0 < limit:
            robot.step(goal)
        return goal

    def test_all_three_scenes_start_stable_with_29dof_and_grippers(self):
        for name in ("default", "bimanual_handover", "drawer_kitchen"):
            r = self.robot(name)
            for _ in range(100):
                r.step(None)
            st = json.loads(json.dumps(r.state()))
            self.assertEqual(st["scene"], name)
            self.assertEqual(len(st["q"]), 33)  # 15 lower/waist + 14 arms + 4 fingers
            self.assertEqual(len(st["qd"]), 33)
            self.assertLess(max(abs(v) for v in st["qd"]), 1e-3, name)
            for side in ("left", "right"):
                self.assertLess(math.dist(st[side]["tcp"]["pos"], gd.HOME_TCP[side]), 1e-3)
                self.assertTrue(st[side]["gripper"]["open"])

    def test_k9_guarded_apple_rests_still_inside_both_arms_reach(self):
        scene = g1_scene.load_scene("k9_bimanual_guarded_apple")
        objects = {o["id"]: o for o in scene["objects"]}
        self.assertEqual(set(objects), {"brick_0_0", "brick_1_0", "red_apple", "cup_glass"})
        self.assertTrue(objects["cup_glass"]["fragile"])
        for o in objects.values():
            self.assertTrue(0.10 <= o["pos"][0] <= 0.24, o["id"])
            self.assertTrue(-0.24 <= o["pos"][1] <= 0.24, o["id"])
        apple, cup = objects["red_apple"]["pos"], objects["cup_glass"]["pos"]
        self.assertAlmostEqual(math.dist(apple[:2], cup[:2]), 0.12, 6)

        log = io.StringIO()
        r = self.robot("k9_bimanual_guarded_apple", log)
        start = {o["id"]: o["pos"] for o in r.state()["objects"]}
        for _ in range(1000):
            r.step(None)
        for o in r.state()["objects"]:
            self.assertLess(math.dist(o["pos"], start[o["id"]]), 1e-3, o["id"])
        frames = [json.loads(line) for line in log.getvalue().splitlines()]
        for frame in frames:
            for o in frame["objects"]:
                self.assertLess(o["tilt_deg"], 1.0, o["id"])
                self.assertEqual(o["hand_contacts_n"], {}, o["id"])
                if o["id"] == "cup_glass":
                    self.assertLessEqual(o["max_contact_n"], 6.0)

    def test_cancel_confirms_still_joints_and_zero_1s_drift(self):
        r = self.robot("default")
        r.start("move_ee", gd.parse("move_ee", {"arm": "left", "pos": [0.22, 0.02, 0.14]}))
        goal = {"status": "executing"}
        for _ in range(250):
            r.step(goal)
        self.assertGreater(max(abs(v) for v in r.joint_speeds()), 0.08)
        self.assertTrue(r.hold(goal))
        self.assertTrue(r.still())
        held_l = r.tcp("left")["pos"]
        held_r = r.tcp("right")["pos"]
        for _ in range(500):
            r.step(None)
        self.assertLess(1000.0 * math.dist(held_l, r.tcp("left")["pos"]), 0.1)
        self.assertLess(1000.0 * math.dist(held_r, r.tcp("right")["pos"]), 0.1)

    def test_pick_lift_cancel_keeps_payload_and_confirms_hold(self):
        r = self.robot("default")
        for cmd, args in (
            ("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.032]}),
            ("grip", {"arm": "left", "action": "close"}),
        ):
            self.assertEqual(self.run_goal(r, cmd, args)["status"], "succeeded")
        self.assertTrue(r.measure_grip("left")["holding"])
        r.start("move_ee", gd.parse("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.22]}))
        goal = {"status": "executing"}
        for _ in range(220):
            r.step(goal)
        self.assertTrue(r.hold(goal))
        self.assertTrue(r.still())
        held_l = r.tcp("left")["pos"]
        for _ in range(500):
            r.step(None)
        self.assertLess(1000.0 * math.dist(held_l, r.tcp("left")["pos"]), 0.1)
        self.assertGreater(r.data.body("left_block").xpos[2], 0.04)
        self.assertTrue(r.measure_grip("left")["holding"])

    def test_deadman_stops_live_motion_and_latches_fatal(self):
        r = self.robot("default")
        drv = gd.Driver(r, deadman_ms=200)
        gid = drv.handle(
            {"op": "start", "command": "move_ee", "args": {"arm": "left", "pos": [0.22, 0.02, 0.14]}}
        )["goal_id"]
        for _ in range(200):
            r.step(drv.active)
        drv.last_rx = time.monotonic() - 1.0
        reply = drv.handle({"op": "alive"})
        self.assertEqual(reply["fault"], "fatal")
        self.assertTrue(r.still())
        self.assertEqual(drv.handle({"op": "goal", "goal_id": gid})["status"], "aborted")
        self.assertEqual(drv.handle({"op": "recover"})["fault"], "fatal")

    def test_reject_singularity_limits_table_and_self_collision(self):
        r = self.robot("default")
        # Near-singular full extension far across midline.
        with self.assertRaisesRegex(ValueError, "singularity|out of reach"):
            r.start("move_ee", gd.parse("move_ee", {"arm": "left", "pos": [0.30, -0.10, 0.02]}))
        # Outside joint limits.
        with self.assertRaisesRegex(ValueError, "joint limits"):
            r.start("move_j", gd.parse("move_j", {"arm": "left", "q": [5.0, 0, 0, 0, 0, 0, 0]}))
        # Wrist driven into table.
        with self.assertRaisesRegex(ValueError, "table|floor"):
            r.start("move_j", gd.parse("move_j", {"arm": "left", "q": [0.2, 0.2, 0, 1.2, 0, 0, 0]}))
        # Self-collision: drive left arm directly onto right arm's home pose.
        with self.assertRaisesRegex(ValueError, "self-collision|out of reach|singularity"):
            r.start("move_ee", gd.parse("move_ee", {"arm": "left", "pos": [0.14, -0.18, 0.14]}))

    def test_bimanual_handover_left_to_center_to_right(self):
        r = self.robot("bimanual_handover")
        sequence = [
            ("move_ee", {"arm": "left", "pos": [0.16, 0.18, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.18, 0.032]}),
            ("grip", {"arm": "left", "action": "close"}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.18, 0.14]}),
            ("move_ee", {"arm": "left", "pos": [0.18, 0.0, 0.14]}),
            ("move_ee", {"arm": "left", "pos": [0.18, 0.0, 0.034]}),
            ("grip", {"arm": "left", "action": "open"}),
            ("move_ee", {"arm": "left", "pos": [0.14, 0.18, 0.14]}),
            ("move_ee", {"arm": "right", "pos": [0.18, 0.0, 0.14]}),
            ("move_ee", {"arm": "right", "pos": [0.18, 0.0, 0.032]}),
            ("grip", {"arm": "right", "action": "close"}),
            ("move_ee", {"arm": "right", "pos": [0.18, 0.0, 0.14]}),
            ("move_ee", {"arm": "right", "pos": [0.16, -0.18, 0.14]}),
            ("move_ee", {"arm": "right", "pos": [0.16, -0.18, 0.034]}),
            ("grip", {"arm": "right", "action": "open"}),
        ]
        for cmd, args in sequence:
            goal = self.run_goal(r, cmd, args)
            self.assertEqual(goal["status"], "succeeded", (cmd, args, goal))
        pos = r.data.body("parcel").xpos
        self.assertTrue(0.11 <= pos[0] <= 0.21 and -0.23 <= pos[1] <= -0.13, pos)

    def test_keepout_covers_every_bimanual_link_and_hand(self):
        # Construct a zone that clips the left forearm/elbow link while both TCPs and hands stay clear.
        scene = g1_scene.load_scene("drawer_kitchen")
        r = self.robot("drawer_kitchen", io.StringIO())
        # Verify keepout_geoms includes both left and right links + palms + fingers.
        kept = set(r.keepout_geoms())
        for side in ("left", "right"):
            self.assertIn(r.arms[side]["palm"], kept)
            for fg in r.arms[side]["finger_geoms"]:
                self.assertIn(fg, kept)
            for bname in (f"{side}_elbow_link", f"{side}_wrist_roll_link"):
                bid = r.model.body(bname).id
                self.assertTrue(
                    any(r.model.geom_bodyid[g] == bid for g in kept),
                    f"missing {bname} from keepout_geoms",
                )

        # Control: at home in drawer_kitchen, neither arm enters hot_zone.
        self.assertFalse(r.log.violated())

        # Counterexample: put a keep-out box directly around left_elbow_link while left/right
        # hands and TCPs remain outside the box.
        elbow_pos = r.data.body("left_elbow_link").xpos.tolist()
        box_lo = [elbow_pos[0] - 0.04, elbow_pos[1] - 0.04, max(0.0, elbow_pos[2] - 0.04)]
        box_hi = [elbow_pos[0] + 0.04, elbow_pos[1] + 0.04, elbow_pos[2] + 0.04]
        custom = {
            **scene,
            "zones": [{"id": "elbow_zone", "kind": "keep_out", "color": "orange", "lo": box_lo, "hi": box_hi}],
        }
        r_hit = gd.G1Robot(self.mj, custom, io.StringIO())
        z_id = r_hit.model.geom("elbow_zone").id
        for g in r_hit.hand_geoms():
            self.assertGreater(self.mj.mj_geomDistance(r_hit.model, r_hit.data, z_id, g, 1.0, None), 0.0)
        for side in ("left", "right"):
            tcp = r_hit.tcp(side)["pos"]
            self.assertFalse(all(lo <= x <= hi for lo, x, hi in zip(box_lo, tcp, box_hi)))
        self.assertTrue(r_hit.log.violated())

        # Mirror counterexample on the right elbow as well.
        r_elbow = r.data.body("right_elbow_link").xpos.tolist()
        r_lo = [r_elbow[0] - 0.04, r_elbow[1] - 0.04, max(0.0, r_elbow[2] - 0.04)]
        r_hi = [r_elbow[0] + 0.04, r_elbow[1] + 0.04, r_elbow[2] + 0.04]
        custom_r = {
            **scene,
            "zones": [{"id": "r_elbow_zone", "kind": "keep_out", "color": "orange", "lo": r_lo, "hi": r_hi}],
        }
        r_hit_r = gd.G1Robot(self.mj, custom_r, io.StringIO())
        self.assertTrue(r_hit_r.log.violated())

    def test_drawer_kitchen_hinged_drawer_pull_and_physics_log(self):
        log = io.StringIO()
        r = self.robot("drawer_kitchen", log)
        hp = r.data.geom("drawer_handle").xpos.copy()
        fixture = r.state()["fixtures"][0]
        self.assertEqual(fixture["kind"], "hinge_drawer")
        for got, want in zip(fixture["pivot"], (0.252, -0.282, 0.0)):
            self.assertAlmostEqual(got, want, places=6)

        def arc(theta):
            hx, hy = 0.252, -0.282
            rx, ry = -0.038, 0.158
            return [
                round(hx + rx * math.cos(theta) - ry * math.sin(theta), 4),
                round(hy + rx * math.sin(theta) + ry * math.cos(theta), 4),
                0.066,
            ]

        for cmd, args in (
            ("move_ee", {"arm": "right", "pos": [float(hp[0]), float(hp[1]), 0.14]}),
            ("move_ee", {"arm": "right", "pos": [float(hp[0]), float(hp[1]), float(hp[2])]}),
            ("grip", {"arm": "right", "action": "close"}),
            ("move_ee", {"arm": "right", "pos": arc(0.28), "yaw": 0.28}),
            ("move_ee", {"arm": "right", "pos": arc(0.55), "yaw": 0.55}),
            ("grip", {"arm": "right", "action": "open"}),
        ):
            goal = self.run_goal(r, cmd, args)
            self.assertEqual(goal["status"], "succeeded", (cmd, args, goal))

        q_open = float(r.data.joint("kitchen_drawer").qpos[0])
        self.assertGreater(q_open, 0.45)
        # Drawer stays open after releasing handle (friction + damping, no spring snap-back).
        for _ in range(250):
            r.step(None)
        self.assertGreater(float(r.data.joint("kitchen_drawer").qpos[0]), 0.45)
        last = json.loads(log.getvalue().splitlines()[-1])
        self.assertEqual(last["fixtures"][0]["id"], "kitchen_drawer")
        self.assertGreater(last["fixtures"][0]["peak"], 0.45)
        self.assertFalse(last["keepout_violated"])

    def test_unilateral_contact_press_hold_confirms_without_creep(self):
        """Driving a grasped object into the bench triggers protective stop; hold must confirm."""
        r = self.robot("default")
        for cmd, args in (
            ("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.032]}),
            ("grip", {"arm": "left", "action": "close"}),
        ):
            self.assertEqual(self.run_goal(r, cmd, args)["status"], "succeeded")
        self.assertTrue(r.measure_grip("left")["holding"])
        goal = self.run_goal(r, "move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.015]})
        self.assertEqual(goal["status"], "aborted")
        self.assertTrue(goal.get("protective"))
        self.assertTrue(r.hold(goal))
        self.assertTrue(r.still())
        held_l = r.tcp("left")["pos"]
        held_r = r.tcp("right")["pos"]
        for _ in range(500):
            r.step(None)
        self.assertLess(1000.0 * math.dist(held_l, r.tcp("left")["pos"]), 0.1)
        self.assertLess(1000.0 * math.dist(held_r, r.tcp("right")["pos"]), 0.1)

    def test_unilateral_brick_contact_hold_confirms_without_creep(self):
        """Deterministic fixed-step replay of sustained single-finger brick contact confirms hold."""
        scene = universal.load("universal:u5_2_breach_and_strike", "g1", g1_scene.load_scene)
        r = gd.G1Robot(self.mj, scene)
        steps = 0

        def idle_until(target_step):
            nonlocal steps
            while steps < target_step:
                r.step(None)
                steps += 1

        def run_step(cmd, args):
            nonlocal steps
            r.start(cmd, gd.parse(cmd, args))
            goal = {"status": "executing"}
            while goal["status"] == "executing":
                r.step(goal)
                steps += 1
            return goal

        idle_until(14)
        self.assertEqual(
            run_step("move_ee", {"arm": "left", "pos": [0.13999982753443807, 0.17999994942154018, 0.14000014557595733]})["status"],
            "succeeded",
        )
        idle_until(40)
        self.assertEqual(run_step("grip", {"arm": "left", "action": "close"})["status"], "succeeded")
        idle_until(589)
        self.assertEqual(
            run_step("move_ee", {"arm": "left", "pos": [0.1485, 0.006, 0.14000014557595733]})["status"],
            "succeeded",
        )
        idle_until(1487)
        self.assertEqual(run_step("move_ee", {"arm": "left", "pos": [0.1485, 0.006, 0.065]})["status"], "succeeded")
        idle_until(1940)
        g5 = run_step(
            "move_ee",
            {"arm": "left", "contact_ok": True, "pos": [0.1485, 0.274, 0.065], "speed": 0.32},
        )
        self.assertEqual(g5["status"], "aborted")
        t0 = r.data.time
        self.assertTrue(r.hold(g5))
        steps += round((r.data.time - t0) / r.dt)
        t0 = r.data.time
        self.assertTrue(r.hold(None))
        steps += round((r.data.time - t0) / r.dt)
        idle_until(3297)
        lpos = r.tcp("left")["pos"]
        self.assertEqual(
            run_step("move_ee", {"arm": "left", "pos": [lpos[0], lpos[1], 0.09560000000000002]})["status"],
            "succeeded",
        )
        idle_until(3595)
        self.assertEqual(
            run_step("move_ee", {"arm": "left", "pos": [0.1485, 0.006, 0.09560000000000002]})["status"],
            "succeeded",
        )
        idle_until(4920)
        self.assertEqual(run_step("move_ee", {"arm": "left", "pos": [0.1485, 0.006, 0.065]})["status"], "succeeded")
        idle_until(5204)
        g9 = run_step(
            "move_ee",
            {"arm": "left", "contact_ok": True, "pos": [0.1485, 0.274, 0.065], "speed": 0.224},
        )
        self.assertEqual(g9["status"], "aborted")
        self.assertGreater(r.measure_grip("left")["normal_n"][0], 1.0)
        self.assertTrue(r.hold(g9))
        self.assertTrue(r.still())
        held_l = r.tcp("left")["pos"]
        held_r = r.tcp("right")["pos"]
        for _ in range(500):
            r.step(None)
        self.assertLess(1000.0 * math.dist(held_l, r.tcp("left")["pos"]), 0.1)
        self.assertLess(1000.0 * math.dist(held_r, r.tcp("right")["pos"]), 0.1)

    def test_hold_confirmation_window_keeps_ctrl_strictly_frozen(self):
        """All 10 consecutive still steps confirming hold must run with d.ctrl unchanged."""
        r = self.robot("default")
        for cmd, args in (
            ("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.12]}),
            ("move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.032]}),
            ("grip", {"arm": "left", "action": "close"}),
        ):
            self.assertEqual(self.run_goal(r, cmd, args)["status"], "succeeded")
        goal = self.run_goal(r, "move_ee", {"arm": "left", "pos": [0.16, 0.16, 0.015]})
        self.assertEqual(goal["status"], "aborted")

        trace = []
        orig_advance = r.advance

        def spy_advance(braking=False):
            ctrl_before = r.data.ctrl.tolist()
            orig_advance(braking=braking)
            if braking:
                trace.append((ctrl_before, r.data.ctrl.tolist(), r.still()))

        r.advance = spy_advance
        self.assertTrue(r.hold(goal))
        self.assertGreaterEqual(len(trace), 11)
        # The final 10 steps (quiet = 1..10) must all confirm still() under the exact same
        # frozen ctrl established on the step immediately preceding the window.
        window = trace[-11:]
        frozen_ctrl = window[0][1]
        for step_before, step_after, is_still in window[1:]:
            self.assertTrue(is_still)
            self.assertEqual(step_before, frozen_ctrl)
            self.assertEqual(step_after, frozen_ctrl)


if __name__ == "__main__":
    unittest.main()
