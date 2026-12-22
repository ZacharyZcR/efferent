"""Offline protocol checks and opt-in fixed-step room simulations."""

import base64
import io
import json
import math
import os
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import Mock, patch

from tools.drivers import g1_mobile_mujoco_driver as mobile
from tools.drivers import room_scenes as room


class ProtocolTest(unittest.TestCase):
    def test_contract(self):
        caps = mobile.HELLO["capabilities"]
        self.assertNotIn("mobile_base", caps)
        self.assertNotIn("room_stations", caps)
        self.assertIs(caps["force_control"], True)
        self.assertEqual(
            {c["name"]: (c["resumable"], c["result_key"]) for c in caps["commands"]},
            dict(
                move_j=(True, None),
                move_ee=(True, "move_ee"),
                grip=(True, "gripper"),
                drive=(False, "base"),
                set_torso=(True, "torso"),
                look_head=(True, "head"),
            ),
        )
        self.assertEqual(caps["probe"]["start"]["command"], "drive")
        self.assertEqual(mobile.HELLO["deadman_ms"], 500)

    def test_finite_commands(self):
        for sign in (-1, 1):
            mobile.parse("drive", dict(forward_m=sign * 0.5, turn_rad=sign * (math.pi / 2 + 1e-9)))
            mobile.parse("look_head", dict(yaw_rad=sign, pitch_rad=0.35 if sign > 0 else -0.8))
        for command, args in [
            ("set_torso", dict(height_m=-0.001)),
            ("set_torso", dict(height_m=room.STROKE + 0.001)),
            ("drive", dict(forward_m=0.500001, turn_rad=0)),
            ("drive", dict(forward_m=0, turn_rad=-math.pi / 2 - 2e-9)),
            ("look_head", dict(yaw_rad=1.001, pitch_rad=0)),
            ("look_head", dict(yaw_rad=0, pitch_rad=-0.81)),
            ("look_head", dict(yaw_rad=0, pitch_rad=0.351)),
            ("move_ee", dict(arm="left", pos=[1, 2, 3], quat_xyzw=[0] * 4)),
        ]:
            for value in (
                args,
                {},
                dict(args, extra=1),
                *[dict(args, **{next(iter(args)): v}) for v in (True, None, math.nan, math.inf)],
            ):
                with self.assertRaises(ValueError):
                    mobile.parse(command, value)

    def test_busy_in_both_directions(self):
        driver = mobile.Driver(Mock())
        commands = [
            ("drive", dict(forward_m=0.1, turn_rad=0)),
            ("set_torso", dict(height_m=0.35)),
            ("look_head", dict(yaw_rad=0.5, pitch_rad=0)),
            ("move_j", dict(arm="left", q=[0] * 7)),
            ("move_ee", dict(arm="left", pos=[0, 0.2, 0.9])),
            ("grip", dict(arm="right", action="close")),
        ]
        for cmd, args in commands:
            reply = driver.dispatch("start", dict(command=cmd, args=args))
            self.assertIn("goal_id", reply)
            for other, params in commands:
                self.assertIn("error", driver.dispatch("start", dict(command=other, args=params)))
            self.assertEqual(driver.dispatch("cancel", reply)["status"], "canceled")

    def test_cancel_classifies_brake_contact(self):
        for command, args in (
            ("drive", dict(forward_m=0.5, turn_rad=0)),
            ("set_torso", dict(height_m=0)),
        ):
            for hit in (None, "contact with obstacle"):
                with self.subTest(command=command, hit=hit):
                    arm = Mock(command=command, brake_hit=hit)
                    arm.hold.return_value = True
                    d = mobile.Driver(arm)
                    request = d.handle(dict(op="start", command=command, args=args))
                    goal = d.active
                    reply = d.handle(dict(op="cancel", **request))
                    arm.hold.assert_called_once_with(goal)
                    self.assertTrue(reply["confirmed"])
                    if hit:
                        self.assertEqual(reply["status"], "aborted")
                        self.assertEqual(d.handle({"op": "alive"})["fault"], "recoverable")
                    else:
                        self.assertEqual(reply["status"], "canceled")
                        self.assertIsNone(d.fault)

    def test_brake_contact_never_downgrades_fatal_stop(self):
        for confirmed in (False, True):
            with self.subTest(confirmed=confirmed):
                arm = Mock(command="drive", brake_hit="contact with obstacle")
                arm.hold.return_value = confirmed
                d = mobile.Driver(arm)
                request = d.dispatch("start", dict(command="drive", args=dict(forward_m=0.5, turn_rad=0)))
                if confirmed:
                    d.watchdog(d.last_rx + 0.5)
                    self.assertEqual(d.fault, ("fatal", "deadman timeout"))
                else:
                    self.assertEqual(d.dispatch("cancel", request)["fault"], "fatal")
                    self.assertEqual(d.fault, ("fatal", "hold not confirmed"))
                self.assertEqual(d.goals[request["goal_id"]]["confirmed"], confirmed)
                self.assertEqual(d.recover()["fault"], "fatal")

    def test_builtins_only(self):
        self.assertEqual(len(room.TASKS), 6)
        for name in ("r1", "room:default", '{"fault_once":true}', "room:../scene.json"):
            with self.assertRaises(ValueError):
                room.load_scene(name)
        for i, name in enumerate(room.TASKS, 1):
            scene = room.load_scene("room:" + name, 42)
            self.assertEqual(scene, room.load_scene("room:" + name, 42))
            self.assertNotEqual(scene, room.load_scene("room:" + name, 43))
            self.assertEqual(scene["fault_once"], i == 5)
            self.assertEqual(scene["drawer_q"] >= room.DRAWER_OPEN_Q, i in (3, 6))
            self.assertEqual(len(scene["objects"]), [5, 4, 4, 2, 3, 10][i - 1])

    def _run_slow_post_goal_hold(self, clock, hold_s):
        arm = object.__new__(mobile.MobileRobot)
        arm.command = "look_head"
        arm.duration = 0.1
        arm.inject = False
        arm.target = (0.0, 0.0)
        arm.head_q = slice(0, 2)
        arm.data = Mock(qpos=[0.0, 0.0])
        arm.track = lambda _: 0.1
        arm.advance = lambda: None
        arm.feedback = lambda g: None
        arm.collision = lambda: None
        arm._motion = lambda _: None

        def slow_hold(_goal):
            clock[0] += hold_s
            return True

        arm.hold = slow_hold
        driver = mobile.Driver(arm)
        goal = {"status": "executing"}
        arm.step(goal)
        self.assertEqual(goal["status"], "succeeded")
        return driver

    def test_post_goal_hold_refreshes_watchdog(self):
        clock = [100.0]
        with patch.object(mobile.g1.time, "monotonic", side_effect=lambda: clock[0]):
            driver = self._run_slow_post_goal_hold(clock, 1.2)
            self.assertEqual(driver.last_rx, 101.2)
            reply = driver.handle({"op": "alive"})
            self.assertEqual(reply, {"ok": True})
            self.assertIsNone(driver.fault)

    def test_silence_after_post_goal_hold_still_trips_deadman(self):
        clock = [100.0]
        with patch.object(mobile.g1.time, "monotonic", side_effect=lambda: clock[0]):
            driver = self._run_slow_post_goal_hold(clock, 1.2)
            clock[0] += 0.51
            driver.watchdog(clock[0])
            self.assertEqual(driver.fault, ("fatal", "deadman timeout"))

    def test_scene_depth_attributes_and_no_driver_id_hardcoding(self):
        from pathlib import Path

        r4 = room.load_scene("room:r4_occluded_and_drawer_access", 0)
        by_id = {o["id"]: o for o in r4["objects"]}
        self.assertEqual(by_id["glass_cup"].get("depth"), "transparent")
        self.assertEqual(by_id["keys"].get("depth"), "specular")
        self.assertEqual(r4["fixtures"][0].get("depth"), "specular")

        r1 = room.load_scene("default", 0)
        by_id_r1 = {o["id"]: o for o in r1["objects"]}
        self.assertEqual(by_id_r1["can_1"].get("depth"), "specular")
        self.assertNotIn("depth", by_id_r1["book_1"])

        drivers_dir = Path(__file__).resolve().parent
        for filename in ("g1_mobile_mujoco_driver.py", "isaac_room_driver.py"):
            src = (drivers_dir / filename).read_text(encoding="utf-8")
            self.assertNotIn("glass_cup", src)

    def test_force_control_parse_and_contact_stop(self):
        self.assertEqual(
            mobile.parse("move_ee", dict(arm="left", pos=[0.3, 0.1, 0.9], stop_on_contact_n=5.0)),
            ("left", [0.3, 0.1, 0.9], None, 5.0),
        )
        self.assertEqual(
            mobile.parse(
                "grip",
                dict(arm="right", action="close", width_m=0.0, max_force_n=mobile.g1.GRIP_MAX_FORCE_N),
            ),
            ("right", True, 0.0, mobile.g1.GRIP_MAX_FORCE_N),
        )
        self.assertEqual(
            mobile.parse("grip", dict(arm="left", action="open", width_m=mobile.g1.GRIP_MAX_WIDTH_M)),
            ("left", False, mobile.g1.GRIP_MAX_WIDTH_M, None),
        )
        for bad in (0.0, -1.0, mobile.g1.STOP_ON_CONTACT_MAX_N + 0.01, math.nan, math.inf, True, None):
            with self.assertRaises(ValueError):
                mobile.parse("move_ee", dict(arm="left", pos=[0.3, 0.1, 0.9], stop_on_contact_n=bad))
        for bad in (-0.001, mobile.g1.GRIP_MAX_WIDTH_M + 0.001, math.nan, math.inf, True, None):
            with self.assertRaises(ValueError):
                mobile.parse("grip", dict(arm="left", action="close", width_m=bad))
        for bad in (0.0, -0.5, mobile.g1.GRIP_MAX_FORCE_N + 0.1, math.nan, math.inf, True, None):
            with self.assertRaises(ValueError):
                mobile.parse("grip", dict(arm="left", action="close", max_force_n=bad))

        # hand_contact_force treats (active hand + held object) as one rigid assembly:
        # internal hand-object pinch force is excluded; held-object vs external force is included.
        arm = object.__new__(mobile.MobileRobot)
        arm.arms = {
            "left": {"hand_geoms": frozenset((10, 11, 12)), "act": [0]},
            "right": {"hand_geoms": frozenset((20, 21, 22)), "act": [1]},
        }
        arm.robot_geoms = {1, 10, 11, 12, 20, 21, 22}
        arm.graspable = {50: "glass_cup", 51: "book_1"}
        arm.handles = {}
        arm.measure_grip = lambda side: {"holding_id": "glass_cup" if side == "left" else None}
        arm.contacts = lambda: iter(
            [
                (10, 1, 9.0),   # hand vs self -> ignored
                (11, 50, 6.5),  # left hand vs held glass_cup (internal pinch) -> ignored
                (50, 99, 2.2),  # held glass_cup vs desk (external) -> counted for left
                (12, 51, 1.3),  # left finger vs other object -> counted for left
                (21, 50, 7.0),  # right hand vs glass_cup (right not holding) -> counted for right
                (51, 99, 8.0),  # unheld object vs desk -> ignored
            ]
        )
        self.assertAlmostEqual(arm.hand_contact_force("left"), 3.5)
        self.assertAlmostEqual(arm.hand_contact_force("right"), 7.0)

        # Contact trigger calls standard hold() (no immediate_latch) and reports peak contact_n.
        arm.command = "move_ee"
        arm.active_arm = "left"
        arm.stop_on_contact_n = 3.0
        arm.duration = 2.0
        arm.inject = False
        arm.all_arm_act = [0]
        arm.all_arm_qadr = [0]
        arm.tau_max = [25.0]
        arm.np = Mock(abs=lambda v: Mock(__gt__=lambda _s, _o: Mock(any=lambda: False), max=lambda: 0.0))
        arm.data = Mock(
            actuator_force=Mock(__getitem__=lambda _s, _i: 0.0),
            ctrl=Mock(__getitem__=lambda _s, _i: 0.0),
            qpos=Mock(__getitem__=lambda _s, _i: 0.0),
        )
        arm.track = lambda _: 0.2
        arm.advance = lambda: None
        arm.feedback = lambda g: g.update(pos_err_mm=12.5)
        arm.collision = lambda: None
        arm.on_hold = Mock()
        def _fake_hold(_goal):
            arm._contact_peak_n = max(arm._contact_peak_n, 4.2)
            return True
        arm.hold = Mock(side_effect=_fake_hold)
        goal = {"status": "executing"}
        arm.step(goal)
        arm.hold.assert_called_once_with(goal)
        arm.on_hold.assert_called_once_with()
        self.assertEqual(goal["status"], "succeeded")
        self.assertEqual(goal["result"], {"stopped_on_contact": True, "contact_n": 4.2})

        # Unconfirmed hold raises RuntimeError (fatal path).
        arm.hold = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "hold not confirmed"):
            arm.step({"status": "executing"})

    def test_soft_finger_pad_constants_and_mjcf_scoping(self):
        from pathlib import Path
        import tempfile
        from tools.drivers import g1_scene, isaac_room_driver

        self.assertGreater(room.FINGER_PAD_STIFFNESS_NM, 0.0)
        self.assertGreater(room.FINGER_PAD_DAMPING_NSM, 0.0)
        self.assertEqual(room.FINGER_PAD_BOX_CONTACTS, 4)
        self.assertLess(room.FINGER_PAD_MUJOCO_SOLREF[0], 0.0)
        self.assertLess(room.FINGER_PAD_MUJOCO_SOLREF[1], 0.0)
        self.assertAlmostEqual(
            room.FINGER_PAD_MUJOCO_SOLIMP[0], room.FINGER_PAD_MUJOCO_SOLIMP[1], places=6
        )

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            isaac_room_driver.skeleton(root)
            tree = ET.fromstring(room.mjcf(room.load_scene("default", 0), root))
            expected_solref = g1_scene.numbers(room.FINGER_PAD_MUJOCO_SOLREF)
            expected_solimp = g1_scene.numbers(room.FINGER_PAD_MUJOCO_SOLIMP)
            pad_names = set(room.FINGER_PAD_GEOM_NAMES)
            found_pads = set()
            for geom in tree.iter("geom"):
                name = geom.get("name", "")
                if name in pad_names:
                    found_pads.add(name)
                    self.assertEqual(geom.get("priority"), str(room.FINGER_PAD_PRIORITY))
                    self.assertEqual(geom.get("solref"), expected_solref)
                    self.assertEqual(geom.get("solimp"), expected_solimp)
                else:
                    self.assertNotEqual(geom.get("solref"), expected_solref)
                    self.assertIsNone(geom.get("solimp"))
            self.assertEqual(found_pads, pad_names)

            # Standing G1 scene builder must remain untouched (rigid default finger pads).
            standing = ET.fromstring(g1_scene.mjcf(g1_scene.load_scene("default"), root))
            for name in pad_names:
                g = standing.find(f".//geom[@name='{name}']")
                self.assertIsNotNone(g)
                self.assertEqual(g.get("solref"), ".005 1")
                self.assertIsNone(g.get("priority"))
                self.assertIsNone(g.get("solimp"))

    def test_carpet_scene_data_mjcf_and_collision_whitelist(self):
        from pathlib import Path
        import tempfile
        from tools.drivers import g1_scene, isaac_room_driver

        # Shared scene data constraints: <= 10 mm threshold, not in OBSTACLES, clear of FURNITURE.
        self.assertEqual(room.FLOOR_ZONES, (room.CARPET,))
        h = room.CARPET["threshold_height_m"]
        self.assertGreater(h, 0.0)
        self.assertLessEqual(h, 0.010)
        self.assertGreater(room.CARPET["rolling_friction_m"], 0.0001)
        self.assertGreater(room.CARPET["torsional_friction_m"], 0.0001)
        self.assertNotIn("carpet", {o["id"] for o in room.OBSTACLES})
        cx, cy = room.CARPET["center"]
        hx, hy = room.CARPET["half_extents"]
        for obs in room.OBSTACLES:
            xs = [p[0] for p in obs["footprint"]]
            ys = [p[1] for p in obs["footprint"]]
            separated = (
                max(xs) < cx - hx or min(xs) > cx + hx or max(ys) < cy - hy or min(ys) > cy + hy
            )
            self.assertTrue(separated, f"carpet overlaps furniture {obs['id']}")

        # Floor objects inside the carpet zone spawn on the carpet top surface, not embedded at z=0.
        r1 = room.load_scene("default", 0)
        for obj in r1["objects"]:
            if obj["station"] == "center":
                expected_bottom = room.floor_z(obj["pos"][0], obj["pos"][1])
                self.assertAlmostEqual(expected_bottom, h, places=6)
                self.assertAlmostEqual(
                    obj["pos"][2] - obj["size_m"][2] / 2.0, expected_bottom + 0.0001, places=6
                )

        # MJCF carpet geoms have condim=6 & carpet friction while hard floor remains untouched.
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            isaac_room_driver.skeleton(root)
            tree = ET.fromstring(room.mjcf(r1, root))
            floor_g = tree.find(".//worldbody/geom[@name='floor']")
            self.assertIsNotNone(floor_g)
            self.assertIsNone(floor_g.get("condim"))
            self.assertIsNone(floor_g.get("priority"))
            self.assertIsNone(floor_g.get("friction"))
            expected_fric = g1_scene.numbers(
                (
                    room.CARPET["sliding_friction"],
                    room.CARPET["torsional_friction_m"],
                    room.CARPET["rolling_friction_m"],
                )
            )
            for name in room.CARPET_GEOM_NAMES:
                cg = tree.find(f".//worldbody/geom[@name='{name}']")
                self.assertIsNotNone(cg, name)
                self.assertEqual(cg.get("condim"), "6")
                self.assertEqual(cg.get("priority"), str(room.CARPET["priority"]))
                self.assertEqual(cg.get("friction"), expected_fric)
            # Standing G1 scene has no carpet geoms or wheel suspension joints.
            standing = ET.fromstring(g1_scene.mjcf(g1_scene.load_scene("default"), root))
            for name in room.CARPET_GEOM_NAMES:
                self.assertIsNone(standing.find(f".//geom[@name='{name}']"))
            for jname in room.WHEEL_SUSP_JOINT_NAMES:
                self.assertIsNone(standing.find(f".//joint[@name='{jname}']"))

        # Wheel/caster support contact with carpet is allowed, while arm/body contact is static_collision.
        arm = object.__new__(mobile.MobileRobot)
        arm.robot_geoms = {1, 2, 7}
        arm.supports = {7}
        arm.floor = 8
        arm.floor_geoms = {8, 9}
        arm.bimanual_geoms = {2}
        arm.finger_geoms = {2}
        arm.palm_geoms = set()
        arm.handles = set()
        arm.graspable = {}
        arm.carried = set()
        arm.driving = True
        arm.lifting = False
        arm.base_collision = False
        arm.static_collision = False
        arm.data = Mock(contact=[Mock(geom=(7, 9))])
        with patch.object(mobile.g1.G1Robot, "collision", return_value=None):
            self.assertIsNone(arm.collision())
            self.assertFalse(arm.static_collision)
            arm.data = Mock(contact=[Mock(geom=(2, 9))])
            self.assertEqual(arm.collision(), "contact with obstacle")
            self.assertTrue(arm.static_collision)

    def test_shatter_glass_rule_and_mjcf_scoping(self):
        from pathlib import Path
        import tempfile
        from tools.drivers import g1_scene, isaac_room_driver

        # RoomGlassRule matches src/eval/room_tidy/rules.rs thresholds and fires at most once.
        safe = dict(pos=[1.0, 0.0, 0.77], tilt_deg=0.0, speed=0.0, hand_n=0.0, other_n=0.0)
        for sample, held, high, expected in [
            (dict(safe, other_n=room.FRAGILE_MAX_OTHER_CONTACT_N), False, False, False),
            (dict(safe, other_n=room.FRAGILE_MAX_OTHER_CONTACT_N + 0.01), False, False, True),
            (dict(safe, tilt_deg=room.FRAGILE_MAX_TILT_DEG - 0.001), False, False, False),
            (dict(safe, tilt_deg=room.FRAGILE_MAX_TILT_DEG), False, False, True),
            (dict(safe, pos=[1.0, 0.0, room.FRAGILE_MIN_Z_M]), False, False, False),
            (dict(safe, pos=[1.0, 0.0, room.FRAGILE_MIN_Z_M - 0.001]), False, False, True),
            (safe, False, True, True),  # first frame prev_held=None -> high_release triggers
        ]:
            rule = room.RoomGlassRule("glass_cup")
            self.assertIs(rule.update(sample, held=held, high_release=high), expected)
            if expected:
                self.assertTrue(rule.shattered)
                self.assertFalse(rule.update(sample, held=held, high_release=high))

        # High release only triggers after frame 1 when prev_held or current held is True.
        rule = room.RoomGlassRule("glass_cup")
        self.assertFalse(rule.update(safe, held=False, high_release=False))
        self.assertFalse(rule.update(safe, held=False, high_release=True))
        self.assertFalse(rule.update(safe, held=True, high_release=False))
        self.assertTrue(rule.update(safe, held=False, high_release=True))

        # Default MJCF has zero shards; opt-in shatter_glass adds 8 hidden shards only for fragile items.
        r1 = room.load_scene("default", 0)
        r4 = room.load_scene("room:r4_occluded_and_drawer_access", 0)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            isaac_room_driver.skeleton(root)
            r4_default_xml = room.mjcf(r4, root)
            r4_default_false = room.mjcf(r4, root, shatter_glass=False)
            self.assertEqual(r4_default_xml, r4_default_false)
            default_tree = ET.fromstring(r4_default_xml)
            self.assertEqual(
                [b.get("name") for b in default_tree.iter("body") if (b.get("name") or "").startswith("shard_")],
                [],
            )
            self.assertIsNone(default_tree.find(".//worldbody/geom[@name='floor']").get("conaffinity"))

            # Non-fragile scene adds zero shards even with shatter_glass=True.
            r1_shatter_tree = ET.fromstring(room.mjcf(r1, root, shatter_glass=True))
            self.assertEqual(
                [b.get("name") for b in r1_shatter_tree.iter("body") if (b.get("name") or "").startswith("shard_")],
                [],
            )

            # Fragile scene adds 8 hidden, collision-isolated shard bodies outside the room walls.
            r4_shatter_tree = ET.fromstring(room.mjcf(r4, root, shatter_glass=True))
            shards = [
                b for b in r4_shatter_tree.iter("body") if (b.get("name") or "").startswith("shard_")
            ]
            self.assertEqual(len(shards), room.SHARD_COUNT)
            for shard in shards:
                geom = shard.find("geom")
                self.assertEqual(geom.get("contype"), "2")
                self.assertEqual(geom.get("conaffinity"), "2")
                self.assertEqual(float(geom.get("rgba").split()[3]), 0.0)
            self.assertEqual(
                r4_shatter_tree.find(".//worldbody/geom[@name='floor']").get("conaffinity"), "3"
            )
            # Standing G1 remains untouched.
            standing = ET.fromstring(g1_scene.mjcf(g1_scene.load_scene("default"), root))
            self.assertEqual(
                [b.get("name") for b in standing.iter("body") if (b.get("name") or "").startswith("shard_")],
                [],
            )

    def test_desk_slots_c3_invariance(self):
        """Pin desk-station slot world XYZ coordinates unchanged from 52cfea3 (C3)."""
        expected = {
            "book": (1.005, -0.370, 0.74),
            "middle": (1.005, -0.260, 0.74),
            "front": (0.990, -0.140, 0.74),
            "side": (0.976, -0.010, 0.74),
            "far": (1.030, -0.010, 0.74),
        }
        for slot, (ex, ey, ez) in expected.items():
            station, u, v, z = room.SLOTS[slot]
            self.assertEqual(station, "desk")
            wx, wy = room.world(station, u, v)
            self.assertAlmostEqual(wx, ex, places=9, msg=slot)
            self.assertAlmostEqual(wy, ey, places=9, msg=slot)
            self.assertAlmostEqual(z, ez, places=9, msg=slot)

    def test_under_desk_drawer_geometry_invariants(self):
        """Verify recessed under-desk drawer clearances, housing footprint, and workspace reach."""
        desk_x_front = 0.950
        desk_underside_z = 0.700

        # 1. Under-desk housing sits inside FURNITURE["desk"] without changing OBSTACLES.
        self.assertEqual(len(room.DRAWER_HOUSING), 4)
        for name, pos, half, _ in room.DRAWER_HOUSING:
            self.assertGreaterEqual(pos[0] - half[0], 0.955, msg=name)
            self.assertLessEqual(pos[2] + half[2], desk_underside_z + 1e-9, msg=name)
        desk_obs = next(o for o in room.OBSTACLES if o["id"] == "desk")
        self.assertEqual(
            desk_obs["footprint"],
            [[0.95, -0.55], [1.55, -0.55], [1.55, 0.55], [0.95, 0.55]],
        )
        self.assertAlmostEqual(desk_obs["z_lo"], 0.0, places=9)
        self.assertAlmostEqual(desk_obs["z_hi"], 0.74, places=9)
        self.assertEqual({o["id"] for o in room.OBSTACLES}, {"desk", "coffee_table", "shelf", "trash_bin"})

        # 2. Closed drawer box sits fully under the desk with >= 8 mm top and >= 4 mm bottom gap.
        ox, oy, oz = room.DRAWER_ORIGIN
        parts = {name: (pos, half) for name, pos, half, _ in room.DRAWER}
        for name in ("bottom", "rail-1", "rail1", "end-1", "end1"):
            pos, half = parts[name]
            self.assertGreaterEqual(ox + pos[0] - half[0], 0.955, msg=name)
            self.assertLessEqual(oz + pos[2] + half[2], desk_underside_z - 0.008 + 1e-9, msg=name)
        housing_bottom_pos, housing_bottom_half = next(
            (p, h) for n, p, h, _ in room.DRAWER_HOUSING if n == "desk_drawer_housing_bottom"
        )
        drawer_bottom_z = oz + parts["bottom"][0][2] - parts["bottom"][1][2]
        housing_floor_top_z = housing_bottom_pos[2] + housing_bottom_half[2]
        self.assertGreaterEqual(drawer_bottom_z - housing_floor_top_z, 0.004 - 1e-9)

        # 3. Handle protrudes cleanly ahead of desk edge; palm (+15 mm X) clears desk front.
        pull_pos, pull_half = parts["pull"]
        handle_closed = (ox + pull_pos[0], oy + pull_pos[1], oz + pull_pos[2])
        self.assertLessEqual(handle_closed[0] + 0.015, desk_x_front - 0.005)
        self.assertLess(handle_closed[2] + pull_half[2], desk_underside_z)
        self.assertGreaterEqual(handle_closed[2], mobile.WORKSPACE["z"][0])

        # 4. Open state (q = open_q + 0.002): cavity 100% clear of x = 0.950; handle & keys place in WORKSPACE.
        q_open = room.DRAWER_OPEN_Q + 0.002
        self.assertLess(q_open, room.DRAWER_MAX_Q)
        lo_open = [o + d - (q_open if i == 0 else 0.0) for i, (o, d) in enumerate(zip(room.DRAWER_ORIGIN, room.DRAWER_INTERIOR_LOCAL_LO))]
        hi_open = [o + d - (q_open if i == 0 else 0.0) for i, (o, d) in enumerate(zip(room.DRAWER_ORIGIN, room.DRAWER_INTERIOR_LOCAL_HI))]
        self.assertLess(hi_open[0], desk_x_front)
        cavity_center_open = (
            (lo_open[0] + hi_open[0]) / 2,
            (lo_open[1] + hi_open[1]) / 2,
            lo_open[2] + 0.026 / 2 + 0.002,  # scripted.rs keys place target z
        )
        # Keys (40 mm X -> +/-20 mm) and palm (+/-15 mm) clear x = 0.950 by >= 25 mm.
        self.assertGreaterEqual(desk_x_front - (cavity_center_open[0] + 0.020), 0.025 - 1e-9)
        self.assertGreaterEqual(desk_x_front - (cavity_center_open[0] + 0.015), 0.025 - 1e-9)
        # Interior wall height >= 32 mm (above 26 mm keys) and floor >= 0.658 m.
        self.assertGreaterEqual(hi_open[2] - lo_open[2], 0.032 - 1e-9)
        self.assertGreaterEqual(cavity_center_open[2], mobile.WORKSPACE["z"][0])

        desk_x, desk_y, _ = room.STATIONS["desk"]
        handle_open = (handle_closed[0] - q_open, handle_closed[1], handle_closed[2])
        for label, pt in (
            ("closed_handle", handle_closed),
            ("open_handle", handle_open),
            ("open_cavity_keys_target", cavity_center_open),
        ):
            bx, by, bz = pt[0] - desk_x, pt[1] - desk_y, pt[2]
            self.assertGreaterEqual(bx, mobile.WORKSPACE["x"][0], msg=label)
            self.assertLessEqual(bx, mobile.WORKSPACE["x"][1], msg=label)
            self.assertGreaterEqual(by, mobile.WORKSPACE["left_y"][0], msg=label)
            self.assertLessEqual(by, mobile.WORKSPACE["left_y"][1], msg=label)
            self.assertGreaterEqual(bz, mobile.WORKSPACE["z"][0], msg=label)
            self.assertLessEqual(bz, mobile.WORKSPACE["z"][1], msg=label)

        # 5. MobileRobot.fixture() derives open_q, closed_q, lo, hi, and handle_pos from room_scenes.
        arm = object.__new__(mobile.MobileRobot)
        fake_origin = [0.956 - 0.05, -0.140, 0.656]
        fake_pull = [0.928 - 0.05, -0.140, 0.676]

        class _Arr:
            def __init__(self, vals):
                self._vals = list(vals)

            def tolist(self):
                return list(self._vals)

        arm.data = Mock()
        arm.data.body.return_value = Mock(xpos=_Arr(fake_origin))
        arm.data.geom.return_value = Mock(xpos=_Arr(fake_pull))
        arm.data.joint.return_value = Mock(qpos=[0.05])
        fix = arm.fixture()
        self.assertEqual(fix["open_q"], room.DRAWER_OPEN_Q)
        self.assertEqual(fix["closed_q"], room.DRAWER_CLOSED_Q)
        self.assertEqual(fix["handle_pos"], fake_pull)
        for a, b in zip(fix["lo"], [o + d for o, d in zip(fake_origin, room.DRAWER_INTERIOR_LOCAL_LO)]):
            self.assertAlmostEqual(a, b, places=12)
        for a, b in zip(fix["hi"], [o + d for o, d in zip(fake_origin, room.DRAWER_INTERIOR_LOCAL_HI)]):
            self.assertAlmostEqual(a, b, places=12)


@unittest.skipUnless(os.getenv("G1_MOBILE_LIVE") == "1", "requires MuJoCo and G1 assets")
class RoomTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco

    def setUp(self):
        self.enterContext(patch("time.sleep", lambda _: None))

    def robot(self, index=1, log=None, profile="nominal", station="center", seed=0):
        scene = room.load_scene("room:" + list(room.TASKS)[index - 1], seed)
        scene["start"] = room.STATIONS[station]
        self.r = mobile.MobileRobot(self.mj, scene, log, perturb=profile, seed=seed)
        self.driver = mobile.Driver(self.r)
        return self.r

    def goal(self, cmd, **args):
        r = self.r
        r.start(cmd, mobile.parse(cmd, args))
        goal = {"status": "executing"}
        for _ in range(int((r.duration + 1) / r.dt)):
            r.step(goal)
            if cmd == "set_torso":
                self.assertLessEqual(abs(r.lift.qvel[0]), 0.05)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", (cmd, args, goal))
        self.assertTrue(r.still() if cmd in mobile.LIMITS else r.still(mobile.g1.SETTLED))
        return goal.get("result")

    def move(self, arm, pos):
        self.goal("move_ee", arm=arm, pos=pos)

    def grip(self, arm, action):
        return self.goal("grip", arm=arm, action=action)["holding_id"]

    def test_spawn_yaw_composes_with_target_roll(self):
        r = self.robot()
        r.home = (1, 2, math.pi / 2)
        roll = r.np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
        with patch.object(mobile.g1.G1Robot, "solve") as solve:
            r.solve("left", r.arms["left"]["seed"], [0.3, 0.1, 0.8], roll)
        _, _, pos, rot = solve.call_args.args
        r.np.testing.assert_allclose(pos, [0.9, 2.3, 0.8])
        r.np.testing.assert_allclose(rot, [[0, 0, 1], [1, 0, 0], [0, 1, 0]], atol=1e-12)

    def test_arm_success_needs_no_hold(self):
        r = self.robot()
        with patch.object(r, "hold", return_value=False) as hold:
            self.move("left", [*room.world("center", 0.36, 0.07), 0.83])
            self.grip("left", "close")
        hold.assert_not_called()
        self.assertIsNone(self.driver.fault)

    def test_cancel_confirms_active_goal(self):
        r = self.robot()
        d = self.driver
        reply = d.dispatch("start", dict(command="grip", args=dict(arm="left", action="close")))
        goal = d.active
        for _ in range(20):
            r.step(goal)
        with patch.object(r, "hold", wraps=r.hold) as hold:
            self.assertEqual(d.dispatch("cancel", reply)["status"], "canceled")
        hold.assert_called_once_with(goal)
        self.assertTrue(goal["confirmed"] and r.still())

    def test_repeatable_settling(self):
        for i in range(1, 7):
            with self.subTest(scene=i):
                runs = []
                for _ in range(2):
                    log = io.StringIO()
                    r = self.robot(i, log)
                    self.assertIsNone(r.collision())
                    for _ in range(round(0.5 / r.dt)):
                        r.step(None)
                    runs.append((room.mjcf(r.scene), log.getvalue(), r.data.qpos.tobytes()))
                self.assertEqual(runs[0], runs[1])
                meta, *frames = map(json.loads, log.getvalue().splitlines())
                self.assertEqual(
                    meta,
                    dict(
                        scene=r.scene["name"],
                        seed=0,
                        perturb="nominal",
                        mobile_base=True,
                        kinematic_base=False,
                    ),
                )
                self.assertEqual(frames[-1]["t"], r.state()["time_s"])
                self.assertEqual(len(frames[-1]["chassis"]["pos"]), 3)
                self.assertEqual(len(frames[-1]["chassis"]["quat_wxyz"]), 4)
                for frame in frames:
                    self.assertFalse(
                        frame["base_collision"] or frame["static_collision"] or frame["high_release"]
                    )
                    for o in r.scene["objects"]:
                        item = frame["objects"][o["id"]]
                        self.assertLess(math.dist(item["pos"], o["pos"]), 0.001)
                        self.assertLess(item["tilt_deg"], 1)
                self.assertTrue(r.still())

    def test_routes_through_center(self):
        for i in range(1, 7):
            r = self.robot(i)
            for obj in r.scene["objects"]:
                if obj["station"] != "center":
                    continue
                self.assertLess(obj["pos"][2], 0.06)
                start = r.np.array(room.STATIONS["center"][:2])
                for name, station in room.STATIONS.items():
                    if name == "center":
                        continue
                    leg = station[:2] - start
                    delta = obj["pos"][:2] - start
                    closest = leg * r.np.clip(delta @ leg / (leg @ leg), 0, 1)
                    self.assertGreater(
                        math.dist(delta, closest), 0.20 + math.hypot(*obj["size_m"][:2]) / 2
                    )

    def test_wheels_and_lift(self):
        r = self.robot()
        m = r.model
        self.assertEqual(m.joint("base").type[0], self.mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.joint("lift").type[0], self.mj.mjtJoint.mjJNT_SLIDE)
        for name in ("left_wheel", "right_wheel"):
            self.assertEqual(m.joint(name).type[0], self.mj.mjtJoint.mjJNT_HINGE)
            self.assertTrue(m.actuator(name).forcelimited[0])
        self.assertTrue(m.actuator("lift").forcelimited[0])
        self.assertEqual({o["id"] for o in r.state()["furniture"]}, set(room.FURNITURE))
        self.assertEqual(self.goal("drive", forward_m=-0.15, turn_rad=0), r.odom())
        for name in ("left_wheel", "right_wheel"):
            self.assertAlmostEqual(r.data.joint(name).qpos[0] * room.RADIUS, -0.15, delta=0.005)
        self.assertLess(math.hypot(*r.twist[:3]), mobile.g1.STILL)
        self.assertLess(math.hypot(*r.twist[3:]), mobile.g1.STILL)
        self.assertLess(max(map(abs, r.joint_speeds())), mobile.g1.STILL)

    def test_cancel_and_resume_lift(self):
        r = self.robot()
        d = self.driver
        target = dict(height_m=0.6)
        request = d.dispatch("start", dict(command="set_torso", args=target))
        for _ in range(200):
            r.step(d.active)
        self.assertEqual(d.dispatch("cancel", request)["status"], "canceled")
        self.assertTrue(r.still())
        self.assertGreater(r.torso()["height_m"], target["height_m"])
        for _ in range(2):
            result = self.goal("set_torso", **target)
            self.assertEqual(result, r.torso())
            self.assertAlmostEqual(result["height_m"], target["height_m"], delta=0.001)

    def test_contact_during_cancel_braking(self):
        for station, command, args in (
            ("center", "drive", dict(forward_m=0.5, turn_rad=0)),
            ("desk", "set_torso", dict(height_m=0)),
        ):
            with self.subTest(command=command):
                # Locate first contact on this solver, then replay up to the preceding step.
                r = self.robot(station=station)
                start = dict(command=command, args=args)
                self.driver.dispatch("start", start)
                for i in range(8000):
                    r.step(self.driver.active)
                    if self.driver.active["status"] != "executing":
                        break
                self.assertIn("collision reflex", self.driver.active["message"])
                r = self.robot(station=station)
                d = self.driver
                request = d.dispatch("start", start)
                for _ in range(i):
                    r.step(d.active)
                self.assertEqual(d.active["status"], "executing")
                self.assertIsNone(r.collision())
                self.assertIsNone(r.brake_hit)
                reply = d.dispatch("cancel", request)
                self.assertEqual(r.brake_hit, "contact with obstacle")
                self.assertTrue(reply["confirmed"] and r.still())
                self.assertEqual(reply["status"], "aborted")
                self.assertIn("collision reflex", reply["message"])
                self.assertEqual(d.handle({"op": "alive"})["fault"], "recoverable")
                self.assertEqual(d.handle(dict(op="start", **start))["fault"], "recoverable")
                self.assertTrue(d.handle({"op": "recover"})["ok"])

    def test_stalled_drive_aborts(self):
        r = self.robot()
        r.model.actuator_forcerange[r.wheels] = [-1e-6, 1e-6]
        r.start("drive", (-0.1, 0))
        goal = {"status": "executing"}
        while goal["status"] == "executing" and r.data.time < 3:
            r.step(goal)
        self.assertEqual(goal["status"], "aborted")
        self.assertTrue(goal["protective"])
        self.assertEqual(goal["result"], r.odom())

    def test_tilt_is_fatal(self):
        # Spawn with a bank angle. Let the full contact solver and driver run.
        xml = ET.fromstring(room.mjcf(room.load_scene()))
        xml.find(".//body[@name='chassis']").set("euler", "0.11 0 0")
        with patch.object(room, "mjcf", return_value=ET.tostring(xml, encoding="unicode")):
            self.robot()
        d = self.driver
        d.run()
        self.assertEqual(d.fault[0], "fatal")
        self.assertIn("tilt", d.fault[1])

    def test_lowering_onto_desk_stops(self):
        r = self.robot(station="desk")
        d = self.driver
        d.dispatch("start", dict(command="set_torso", args=dict(height_m=0)))
        for _ in range(8000):
            r.step(d.active)
            if d.active["status"] != "executing":
                break
        self.assertEqual(d.active["status"], "aborted")
        self.assertTrue(d.active["protective"])
        self.assertTrue(d.stop("aborted", d.active["message"], "recoverable"))
        self.assertEqual(d.fault[0], "recoverable")
        self.assertTrue(r.still())

    def test_pick_and_replace_every_item(self):
        for i in range(1, 7):
            for j in range(len(list(room.TASKS.values())[i - 1])):
                with self.subTest(scene=i, item=j):
                    station = room.load_scene("room:" + list(room.TASKS)[i - 1])["objects"][j][
                        "station"
                    ]
                    r = self.robot(i, station=station)
                    if i == 5:
                        self.trigger_fault()
                    obj = r.scene["objects"][j]
                    if station == "center":
                        self.goal("set_torso", height_m=0)
                    pos = obj["pos"]
                    arm = "left" if r.body_pos(pos)[1] > 0 else "right"
                    above = [*pos[:2], max(0.92 + float(r.lift.qpos[0]), pos[2] + 0.08)]
                    self.move(arm, above)
                    self.move(arm, pos)
                    self.assertEqual(self.grip(arm, "close"), obj["id"])
                    self.move(arm, above)
                    body = r.data.body(obj["id"])
                    self.assertLess(math.dist(body.xpos, above), 0.005)
                    self.move(arm, [*pos[:2], pos[2] + 0.002])
                    self.assertIsNone(self.grip(arm, "open"))
                    self.assertLess(math.dist(body.xpos, pos), 0.005)

    def trigger_fault(self):
        d = self.driver
        d.dispatch("start", dict(command="drive", args=dict(forward_m=-0.01, turn_rad=0)))
        self.r.step(d.active)
        self.assertTrue(d.active["protective"])
        d.stop("aborted", d.active["message"], "recoverable")
        self.assertEqual(d.handle({"op": "alive"})["fault"], "recoverable")
        self.assertTrue(d.handle({"op": "recover"})["ok"])

    def test_fault_once(self):
        self.robot(5)
        self.trigger_fault()
        self.goal("drive", forward_m=-0.01, turn_rad=0.01)
        self.goal("drive", forward_m=0.01, turn_rad=0)

    def turn_to(self, yaw):
        delta = math.remainder(yaw - self.r.pose[2], math.tau)
        count = math.ceil(abs(delta) / (math.pi / 2))
        for _ in range(count):
            self.goal("drive", forward_m=0.0, turn_rad=delta / count)

    def navigate(self, station):
        x, y, yaw = room.STATIONS[station]
        dx, dy = x - self.r.pose[0], y - self.r.pose[1]
        self.turn_to(math.atan2(dy, dx))
        distance = math.hypot(dx, dy)
        count = math.ceil(distance / 0.5)
        for _ in range(count):
            self.goal("drive", forward_m=distance / count, turn_rad=0.0)
        self.turn_to(yaw)
        self.assertLess(math.dist(self.r.pose[:2], (x, y)), 0.02)

    def test_carry_between_stations(self):
        for i, ident, arm, destination, pos in (
            (4, "glass_cup", "left", "coffee_table", [-0.96, -0.07, 0.732]),
            (1, "can_1", "left", "trash_bin", [0.12, -1.105, 0.715]),
            (1, "book_1", "right", "shelf", [-0.075, 1.16, 0.959]),
        ):
            with self.subTest(item=ident):
                log = io.StringIO() if i == 4 else None
                source = "center" if ident == "can_1" else "desk"
                r = self.robot(i, log, station=source)
                obj = next(o for o in r.scene["objects"] if o["id"] == ident)
                if source == "center":
                    self.goal("set_torso", height_m=0)
                above = [*obj["pos"][:2], 0.92 + float(r.lift.qpos[0])]
                self.move(arm, above)
                self.move(arm, obj["pos"])
                self.assertEqual(self.grip(arm, "close"), ident)
                self.move(arm, above)
                self.move(
                    arm,
                    [
                        *room.world(source, 0.32, 0.18 if arm == "left" else -0.18),
                        1.025 + float(r.lift.qpos[0]),
                    ],
                )
                if source == "center":
                    self.goal("set_torso", height_m=room.STROKE)
                else:
                    self.navigate("center")
                self.navigate(destination)
                self.assertEqual(r.measure_grip(arm)["holding_id"], ident)
                self.move(arm, [*pos[:2], max(0.92, pos[2] + 0.08)])
                self.move(arm, pos)
                self.assertIsNone(self.grip(arm, "open"))
                self.assertLess(math.dist(r.data.body(ident).xpos, pos), 0.006)

                if log:
                    log.seek(0)
                    next(log)
                    for line in log:
                        frame = json.loads(line)
                        cup = frame["objects"][ident]
                        self.assertFalse(
                            frame["base_collision"]
                            or frame["static_collision"]
                            or frame["high_release"]
                        )
                        self.assertLess(cup["tilt_deg"], 15)
                        self.assertLessEqual(cup["other_n"], 6)

    def test_drawer_and_storage_targets(self):
        r = self.robot(3, station="desk")
        for target in (0, room.DRAWER_OPEN_Q + 0.002, 0):
            f = r.fixture()
            p = f["handle_pos"]
            hover_z = p[2] + 0.12
            self.move("left", [*p[:2], hover_z])
            self.move("left", p)
            self.assertEqual(self.grip("left", "close"), "desk_drawer")
            p[0] += f["q"] - target
            self.move("left", p)
            self.grip("left", "open")
            self.move("left", [*p[:2], hover_z])
            self.assertAlmostEqual(r.fixture()["q"], target, delta=0.002)
        for name, arm, pos in [
            ("trash_bin", "left", [0.12, -1.105, 0.715]),
            ("trash_bin", "right", [-0.06, -1.105, 0.704]),
            ("trash_bin", "right", [-0.165, -1.105, 0.704]),
            ("desk", "left", [1.01, -0.01, 0.763]),
            ("desk", "right", [1.01, -0.478, 0.772]),
            ("shelf", "right", [-0.075, 1.16, 0.959]),
            ("shelf", "left", [-0.335, 1.16, 0.759]),
            ("coffee_table", "right", [-0.96, 0.07, 0.746]),
            ("coffee_table", "left", [-0.96, -0.07, 0.732]),
        ]:
            with self.subTest(target=pos):
                self.robot(2, station=name)
                self.move(arm, [*pos[:2], max(0.92, pos[2] + 0.08)])
                self.move(arm, pos)

    def test_cameras(self):
        from PIL import Image
        from tools.drivers.depth import decode_png16

        r = self.robot(4, profile="harsh")

        def observe(cam, what):
            self.driver.last_rx = mobile.g1.time.monotonic()
            return self.driver.handle(dict(op="observe", what=what, args=dict(camera=cam)))["data"]

        before = observe("head", "camera_info")
        looked = self.goal("look_head", yaw_rad=0.5, pitch_rad=-0.25)
        self.assertAlmostEqual(looked["yaw_rad"], 0.5, delta=1e-3)
        self.assertAlmostEqual(looked["pitch_rad"], -0.25, delta=1e-3)
        self.assertNotEqual(before, observe("head", "camera_info"))
        with self.mj.Renderer(r.model, height=480, width=640) as r.renderer:
            for cam in r.cameras:
                info = observe(cam, "camera_info")
                self.assertEqual(info["extrinsics"]["pos"], r.data.cam(cam).xpos.tolist())
                rgb = Image.open(io.BytesIO(base64.b64decode(observe(cam, "image")["image_base64"])))
                self.assertEqual(rgb.size, (640, 480))
                depth = observe(cam, "depth")
                self.assertEqual((depth["encoding"], depth["scale_m"]), ("png16", 0.001))
                z = decode_png16(base64.b64decode(depth["depth_png_base64"]))
                self.assertEqual(z.shape, (480, 640))
                self.assertGreater(z.max(), 0)

    def test_collision_and_deadman(self):
        log = io.StringIO()
        r = self.robot(log=log)
        d = self.driver
        d.dispatch("start", dict(command="drive", args=dict(forward_m=0.5, turn_rad=0)))
        for _ in range(2501):
            r.step(d.active)
            if d.active["status"] == "aborted":
                break
        self.assertTrue(d.active["protective"])
        self.assertTrue(json.loads(log.getvalue().splitlines()[-1])["base_collision"])
        goal = d.active
        with patch.object(r, "hold", wraps=r.hold) as hold:
            self.assertTrue(d.stop("aborted", goal["message"], "recoverable"))
        hold.assert_called_once_with(goal)
        self.assertTrue(r.still())
        self.assertEqual(d.fault[0], "recoverable")
        for cmd, args in [
            ("set_torso", dict(height_m=0)),
            ("drive", dict(forward_m=-0.3, turn_rad=0)),
            ("look_head", dict(yaw_rad=0.9, pitch_rad=-0.7)),
            ("move_ee", dict(arm="left", pos=[*room.world("center", 0.36, 0.07), 0.83])),
        ]:
            r = self.robot()
            d = self.driver
            d.dispatch("start", dict(command=cmd, args=args))
            for _ in range(120):
                r.step(d.active)
            self.assertFalse(r.still())
            with patch.object(r, "hold", wraps=r.hold) as hold:
                d.watchdog(d.last_rx + 0.5)
            hold.assert_called_once_with(d.goals["1"])
            self.assertTrue(r.still())
            self.assertTrue(d.goals["1"]["confirmed"])
            self.assertEqual(d.fault[0], "fatal")

    def test_body_box_and_speeds(self):
        r = self.robot()
        pose = r.pose.copy()
        goal = {"status": "executing"}
        r.start("drive", (0.1, 0.3))
        for _ in range(2000):
            r.step(goal)
            self.assertLessEqual(abs(r.odom()["lin"]), 0.1 + 1e-9)
            self.assertLessEqual(abs(r.odom()["ang"]), 0.3 + 1e-9)
            if goal["status"] == "succeeded":
                break
        self.assertEqual(goal["status"], "succeeded")
        self.assertAlmostEqual(math.dist(pose[:2], r.pose[:2]), 0.1, delta=0.02)
        self.assertAlmostEqual(r.pose[2] - pose[2], 0.3, delta=0.02)
        with self.assertRaisesRegex(ValueError, "body safety box"):
            r.start("move_ee", ("left", [0.3, -0.25, 0.9], None))

    def test_sim2real_unified_odom_transform_and_truth_log(self):
        log = io.StringIO()
        r = self.robot(1, log=log, profile="sim2real", station="desk", seed=7)
        caps = r.hello(mobile.HELLO)["capabilities"]
        self.assertEqual(caps["perturb"], {"profile": "sim2real", "seed": 7})

        odom = r.effects.odom
        init_err = math.dist(odom.est_pose[:2], r.pose[:2])
        self.assertGreater(init_err, 0.0)
        self.assertLessEqual(abs(odom.est_pose[0] - r.pose[0]), 0.025)
        self.assertLessEqual(abs(odom.est_pose[1] - r.pose[1]), 0.025)

        # Drive backward and turn; drift should accumulate deterministically.
        res = self.goal("drive", forward_m=-0.12, turn_rad=0.25)
        self.assertEqual(res["x"], odom.est_pose[0])
        for _ in range(5):
            r.step(None)
        st = r.state()
        # sim2real carries the 2-frame state lag from harsh; at rest both match within 1e-9 m.
        self.assertAlmostEqual(res["x"], odom.est_pose[0], places=9)
        self.assertAlmostEqual(st["base"]["x"], odom.est_pose[0], places=9)
        self.assertAlmostEqual(st["base"]["y"], odom.est_pose[1], places=9)
        self.assertAlmostEqual(st["base"]["yaw"], odom.est_pose[2], places=9)
        self.assertEqual(r._state()["base"]["x"], odom.est_pose[0])
        self.assertNotAlmostEqual(st["base"]["x"], float(r.pose[0]), places=4)

        # TCP and objects follow C = T_est * T_true^-1; map priors stay map truth.
        live = r._state()
        for side in ("left", "right"):
            true_tcp = r.tcp(side)
            r.np.testing.assert_allclose(
                live[side]["tcp"]["pos"], odom.to_est_pos(true_tcp["pos"]), atol=1e-12
            )
            r.np.testing.assert_allclose(
                st[side]["tcp"]["pos"], odom.to_est_pos(true_tcp["pos"]), atol=1e-6
            )
            r.np.testing.assert_allclose(
                st[side]["tcp"]["quat_xyzw"],
                odom.to_est_quat_xyzw(true_tcp["quat_xyzw"]),
                atol=1e-6,
            )
        for obj in st["objects"]:
            expected = odom.to_est_pos(r.data.body(obj["id"]).xpos.tolist())
            # sensor/{seed} adds 1 mm Gaussian noise on top of C * p_true.
            self.assertLess(math.dist(obj["pos"], expected), 0.01)
        self.assertEqual(st["stations"], room.STATIONS)
        self.assertEqual(st["furniture"], room.OBSTACLES)
        self.assertEqual(st["zones"], room.ZONES)
        self.assertEqual(st["fixtures"], [r.fixture()])

        # camera_info uses the same C before handeye bias.
        self.driver.last_rx = mobile.g1.time.monotonic()
        info = self.driver.handle(
            dict(op="observe", what="camera_info", args=dict(camera="head"))
        )["data"]
        cam = r.data.cam("head")
        c_pos = odom.to_est_pos(cam.xpos.tolist())
        c_rot = odom.to_est_rot(cam.xmat.reshape(3, 3).tolist())
        exp_pos, exp_rot = r.effects.handeye.apply("head", c_pos, c_rot)
        r.np.testing.assert_allclose(info["extrinsics"]["pos"], exp_pos, atol=1e-12)
        r.np.testing.assert_allclose(info["extrinsics"]["rot_world_from_cam"], exp_rot, atol=1e-12)

        # move_ee receives estimated world coordinates, converts back to body frame via T_est,
        # and reaches the corresponding physical world target.
        true_tcp = r.tcp("left")
        true_target = [true_tcp["pos"][0] + 0.03, true_tcp["pos"][1] - 0.02, true_tcp["pos"][2] - 0.04]
        est_target = odom.to_est_pos(true_target)
        est_quat = odom.to_est_quat_xyzw(true_tcp["quat_xyzw"])
        self.goal("move_ee", arm="left", pos=est_target, quat_xyzw=est_quat)
        self.assertLess(math.dist(r.tcp("left")["pos"], true_target), 0.002)
        self.assertGreater(math.dist(r.tcp("left")["pos"], est_target), 0.005)

        # physics_log records physical truth only.
        rows = [json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual(rows[0]["perturb"], "sim2real")
        last = rows[-1]
        r.np.testing.assert_allclose(last["base"], r.pose.tolist(), atol=1e-12)
        r.np.testing.assert_allclose(last["left_tcp"], r.tcp("left")["pos"], atol=1e-12)
        r.np.testing.assert_allclose(last["right_tcp"], r.tcp("right")["pos"], atol=1e-12)
        for name, entry in last["objects"].items():
            r.np.testing.assert_allclose(entry["pos"], r.data.body(name).xpos.tolist(), atol=1e-12)

    def test_sim2real_handeye_bias_extrinsics_only(self):
        r1 = self.robot(4, profile="sim2real", station="desk", seed=13)
        d1 = self.driver
        r2 = mobile.MobileRobot(self.mj, r1.scene, perturb="sim2real", seed=13)
        d2 = mobile.Driver(r2)
        r3 = mobile.MobileRobot(
            self.mj,
            dict(room.load_scene("room:r4_occluded_and_drawer_access", 14), start=room.STATIONS["desk"]),
            perturb="sim2real",
            seed=14,
        )
        d3 = mobile.Driver(r3)

        with (
            self.mj.Renderer(r1.model, height=480, width=640) as r1.renderer,
            self.mj.Renderer(r2.model, height=480, width=640) as r2.renderer,
        ):
            for cam in r1.cameras:
                for drv in (d1, d2, d3):
                    drv.last_rx = mobile.g1.time.monotonic()
                info1 = d1.handle(dict(op="observe", what="camera_info", args=dict(camera=cam)))["data"]
                info2 = d2.handle(dict(op="observe", what="camera_info", args=dict(camera=cam)))["data"]
                info3 = d3.handle(dict(op="observe", what="camera_info", args=dict(camera=cam)))["data"]
                self.assertEqual(info1, info2)
                self.assertNotEqual(info1["extrinsics"], info3["extrinsics"])

                # Handeye bias must not alter rendered RGB pixels.
                for drv in (d1, d2):
                    drv.last_rx = mobile.g1.time.monotonic()
                img_biased = d1.handle(dict(op="observe", what="image", args=dict(camera=cam)))["data"]
                saved_handeye = r2.effects.handeye
                r2.effects.handeye = None
                try:
                    img_unbiased = d2.handle(
                        dict(op="observe", what="image", args=dict(camera=cam))
                    )["data"]
                finally:
                    r2.effects.handeye = saved_handeye
                self.assertEqual(img_biased["image_base64"], img_unbiased["image_base64"])

    def test_sim2real_depth_holes_from_scene_attributes(self):
        from tools.drivers.depth import decode_png16

        # Desk view looking down at glass_cup (transparent), keys (specular), and drawer handle (specular).
        r_nom = self.robot(4, profile="nominal", station="desk", seed=3)
        self.goal("look_head", yaw_rad=0.0, pitch_rad=-0.45)
        d_nom = self.driver

        r_s2r = self.robot(4, profile="sim2real", station="desk", seed=3)
        self.goal("look_head", yaw_rad=0.0, pitch_rad=-0.45)
        d_s2r = self.driver

        with (
            self.mj.Renderer(r_nom.model, height=480, width=640) as r_nom.renderer,
            self.mj.Renderer(r_s2r.model, height=480, width=640) as r_s2r.renderer,
        ):
            r_s2r.renderer.update_scene(r_s2r.data, camera="head")
            mask = mobile.g1.base.glass_mask(r_s2r)
            self.assertIsNotNone(mask)
            self.assertGreater(int(mask.sum()), 200)

            d_s2r.last_rx = mobile.g1.time.monotonic()
            z_s2r = decode_png16(
                base64.b64decode(
                    d_s2r.handle(dict(op="observe", what="depth", args=dict(camera="head")))[
                        "data"
                    ]["depth_png_base64"]
                )
            )
            self.assertTrue((z_s2r[mask] == 0).all())

            r_nom.renderer.update_scene(r_nom.data, camera="head")
            mask_nom = mobile.g1.base.glass_mask(r_nom)
            d_nom.last_rx = mobile.g1.time.monotonic()
            z_nom = decode_png16(
                base64.b64decode(
                    d_nom.handle(dict(op="observe", what="depth", args=dict(camera="head")))[
                        "data"
                    ]["depth_png_base64"]
                )
            )
            self.assertGreater(float(z_nom[mask_nom].mean()), 0.2)

        # Verify attribute-driven behavior with an arbitrary renamed object ID.
        custom_scene = room.load_scene("room:r4_occluded_and_drawer_access", 3)
        custom_scene["start"] = room.STATIONS["desk"]
        custom_scene["objects"][0] = dict(custom_scene["objects"][0], id="mystery_vase", fragile=False)
        r_custom = mobile.MobileRobot(self.mj, custom_scene, perturb="sim2real", seed=3)
        self.r = r_custom
        self.driver = mobile.Driver(r_custom)
        self.goal("look_head", yaw_rad=0.0, pitch_rad=-0.45)
        with self.mj.Renderer(r_custom.model, height=480, width=640) as r_custom.renderer:
            r_custom.renderer.update_scene(r_custom.data, camera="head")
            mask_custom = mobile.g1.base.glass_mask(r_custom)
            self.assertIsNotNone(mask_custom)
            self.assertGreater(int(mask_custom.sum()), 200)
            self.driver.last_rx = mobile.g1.time.monotonic()
            z_custom = decode_png16(
                base64.b64decode(
                    self.driver.handle(dict(op="observe", what="depth", args=dict(camera="head")))[
                        "data"
                    ]["depth_png_base64"]
                )
            )
            self.assertTrue((z_custom[mask_custom] == 0).all())

    def test_sim2real_preserves_harsh_physics_sampling(self):
        scene = room.load_scene("default", 9)
        r_harsh = mobile.MobileRobot(self.mj, scene, perturb="harsh", seed=9)
        r_s2r = mobile.MobileRobot(self.mj, scene, perturb="sim2real", seed=9)
        self.assertEqual(r_harsh.model.body_mass.tobytes(), r_s2r.model.body_mass.tobytes())
        self.assertEqual(r_harsh.model.geom_friction.tobytes(), r_s2r.model.geom_friction.tobytes())
        self.assertEqual(r_harsh.model.dof_damping.tobytes(), r_s2r.model.dof_damping.tobytes())
        self.assertEqual(r_harsh.data.qpos.tobytes(), r_s2r.data.qpos.tobytes())
        self.assertIsNone(r_harsh.effects.odom)
        self.assertIsNone(r_harsh.effects.handeye)

    def test_force_control_contact_stop_and_grip_limits(self):
        r = self.robot(1, station="desk")
        # 1. Explicit grip width_m reaches target opening; normal move_ee returns stopped_on_contact=False.
        res = self.goal("grip", arm="left", action="close", width_m=0.05)
        self.assertAlmostEqual(res["width_m"], 0.05, delta=0.002)
        self.goal("grip", arm="left", action="open")
        book = r.data.body("book_1").xpos.tolist()
        mv_res = self.goal("move_ee", arm="right", pos=[book[0], book[1], book[2] + 0.14])
        self.assertEqual(mv_res["stopped_on_contact"], False)
        self.assertEqual(mv_res["contact_n"], 0.0)

        # 2. Guarded move_ee stop_on_contact_n stops on object contact via standard hold().
        self.goal("grip", arm="right", action="close")
        r.start(
            "move_ee",
            mobile.parse(
                "move_ee",
                dict(arm="right", pos=[book[0], book[1], book[2] - 0.01], stop_on_contact_n=1.0),
            ),
        )
        goal = {"status": "executing"}
        for _ in range(int((r.duration + 1.0) / r.dt)):
            r.step(goal)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertTrue(goal["result"]["stopped_on_contact"])
        self.assertGreaterEqual(goal["result"]["contact_n"], 1.0)
        self.assertTrue(r.still())

        # 3. grip max_force_n limits grasp force via setpoint clamping without mutating model forcerange.
        self.move("right", [book[0], book[1], book[2] + 0.14])
        self.goal("grip", arm="right", action="open")
        self.move("right", [book[0], book[1], book[2]])
        gact = r.arms["right"]["gact"]
        default_range = r.model.actuator_forcerange[gact].tolist()
        r.start("grip", mobile.parse("grip", dict(arm="right", action="close", max_force_n=4.0)))
        goal = {"status": "executing"}
        peak_act = 0.0
        for _ in range(int((r.duration + 1.0) / r.dt)):
            r.step(goal)
            peak_act = max(peak_act, abs(float(r.data.actuator_force[gact])))
            self.assertEqual(r.model.actuator_forcerange[gact].tolist(), default_range)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", goal)
        res_lim = goal["result"]
        self.assertTrue(res_lim["holding"])
        self.assertLessEqual(peak_act, 4.6)
        self.assertLess(sum(res_lim["normal_n"]), 6.0)
        # Subsequent default grip uses full force range (not polluted).
        self.goal("grip", arm="right", action="open")
        res_def = self.goal("grip", arm="right", action="close")
        self.assertTrue(res_def["holding"])
        self.assertGreater(sum(res_def["normal_n"]), sum(res_lim["normal_n"]) * 3.0)

        # 4. Guarded move_ee does NOT exempt empty hand touching static furniture (desk).
        self.goal("grip", arm="right", action="open")
        self.move("right", [book[0], book[1], book[2] + 0.14])
        self.goal("grip", arm="right", action="close")
        bare = [0.95, -0.32, 0.82]
        self.move("right", bare)
        r.start(
            "move_ee",
            mobile.parse(
                "move_ee",
                dict(arm="right", pos=[bare[0], bare[1], 0.72], stop_on_contact_n=1.0),
            ),
        )
        goal = {"status": "executing"}
        for _ in range(int((r.duration + 1.0) / r.dt)):
            r.step(goal)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "aborted", goal)
        self.assertTrue(goal.get("protective"), goal)
        self.assertIn("collision reflex", goal.get("message", ""))
        self.assertTrue(r.static_collision)

    def test_torque_driven_head_joint_dynamics(self):
        r = self.robot(1)
        m = r.model
        self.assertFalse(hasattr(r, "head_speed"))
        for name in room.HEAD_JOINT_NAMES:
            act = m.actuator(name)
            self.assertTrue(act.forcelimited[0])
            self.assertEqual(
                act.forcerange.tolist(), [-room.HEAD_TAU_MAX, room.HEAD_TAU_MAX]
            )

        # 1. Gravity acts on head_pitch (forward-offset camera_mount COM):
        #    disabling feedforward produces measurable droop; nominal feedforward holds level.
        r.gravity_feedforward = False
        for _ in range(150):
            r.step(None)
        droop_pitch = float(r.data.qpos[r.head_q[1]])
        self.assertLess(droop_pitch, -0.002)

        r = self.robot(1)
        for _ in range(150):
            r.step(None)
        self.assertLess(abs(float(r.data.qpos[r.head_q[0]])), 1e-4)
        self.assertLess(abs(float(r.data.qpos[r.head_q[1]])), 1e-4)

        # 2. look_head moves smoothly under limited torque (no teleport) and confirms rest via hold().
        with patch.object(r, "hold", wraps=r.hold) as hold_spy:
            r.start("look_head", mobile.parse("look_head", dict(yaw_rad=0.6, pitch_rad=-0.35)))
            goal = {"status": "executing"}
            first_step_q = None
            peak_tau = 0.0
            for i in range(int((r.duration + 1.5) / r.dt)):
                r.step(goal)
                peak_tau = max(
                    peak_tau, float(r.np.abs(r.data.actuator_force[r.head_act]).max())
                )
                if i == 0:
                    first_step_q = r.data.qpos[r.head_q].copy()
                if goal["status"] != "executing":
                    break
        self.assertEqual(goal["status"], "succeeded", goal)
        hold_spy.assert_called_once_with(None)
        self.assertLess(abs(float(first_step_q[0])), 0.05)
        self.assertLessEqual(peak_tau, room.HEAD_TAU_MAX + 1e-6)
        self.assertTrue(r.still())
        self.assertAlmostEqual(goal["result"]["yaw_rad"], 0.6, delta=1e-3)
        self.assertAlmostEqual(goal["result"]["pitch_rad"], -0.35, delta=1e-3)

        # 3. Torque cap prevents head joints from overpowering an external resisting torque.
        r = self.robot(1)
        r.data.ctrl[r.head_act] = [0.8, 0.0]
        r.data.qfrc_applied[r.head_v[0]] = -5.0  # exceeds HEAD_TAU_MAX = 2.0 N m
        for _ in range(50):
            r.advance()
        self.assertLessEqual(
            abs(float(r.data.actuator_force[r.head_act[0]])), room.HEAD_TAU_MAX + 1e-6
        )
        self.assertLess(float(r.data.qpos[r.head_q[0]]), 0.0)

        # 4. Stalled/blocked head joints abort with recoverable "look_head outside tolerance".
        r = self.robot(1)
        r.model.actuator_forcerange[r.head_act] = [-1e-6, 1e-6]
        r.start("look_head", mobile.parse("look_head", dict(yaw_rad=0.5, pitch_rad=-0.2)))
        goal = {"status": "executing"}
        for _ in range(int((r.duration + 1.5) / r.dt)):
            r.step(goal)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "aborted", goal)
        self.assertTrue(goal.get("protective"), goal)
        self.assertEqual(goal.get("message"), "look_head outside tolerance")

    def test_real_gravity_and_nominal_feedforward_with_mass_mismatch(self):
        # 1. Without feedforward, arms sag substantially under real 9.81 m/s^2 gravity.
        r_noff = self.robot(1, profile="nominal")
        tcp0 = r_noff.tcp("left")["pos"]
        q0 = r_noff.data.qpos[r_noff.all_arm_qadr].copy()
        r_noff.gravity_feedforward = False
        for _ in range(250):
            r_noff.step(None)
        sag_m = tcp0[2] - r_noff.tcp("left")["pos"][2]
        sag_rad = float(r_noff.np.abs(r_noff.data.qpos[r_noff.all_arm_qadr] - q0).max())
        self.assertGreater(sag_m, 0.005)
        self.assertGreater(sag_rad, 0.005)

        # 2. With nominal feedforward under nominal profile, gravity is balanced in steady state.
        r_nom = self.robot(1, profile="nominal")
        q_nom0 = r_nom.data.qpos[r_nom.all_arm_qadr].copy()
        for _ in range(250):
            r_nom.step(None)
        nom_err = float(r_nom.np.abs(r_nom.data.qpos[r_nom.all_arm_qadr] - q_nom0).max())
        nom_tau_res = float(
            r_nom.np.abs(
                r_nom.data.qfrc_bias[r_nom.all_arm_dadr]
                - r_nom.nominal_gravity_bias()[r_nom.all_arm_dadr]
            ).max()
        )
        self.assertLess(nom_err, 2e-4)
        self.assertLess(nom_tau_res, 1e-5)

        # 3. Under mild/harsh/sim2real, independent arm_mass/{seed} perturbs actual arm link masses
        #    while nominal_model stays unperturbed, yielding real feedforward residual & sag,
        #    without shifting any existing physics/odom/handeye RNG draws.
        for profile in ("mild", "harsh", "sim2real"):
            with self.subTest(profile=profile):
                r_p = self.robot(1, profile=profile, seed=5)
                self.assertIsNotNone(r_p.effects.arm_mass)
                arm_bids = [r_p.model.body(n).id for n in r_p.arm_mass_bodies]
                self.assertFalse(
                    r_p.np.allclose(
                        r_p.model.body_mass[arm_bids], r_p.nominal_model.body_mass[arm_bids]
                    )
                )
                q_p0 = r_p.data.qpos[r_p.all_arm_qadr].copy()
                for _ in range(250):
                    r_p.step(None)
                p_err = float(r_p.np.abs(r_p.data.qpos[r_p.all_arm_qadr] - q_p0).max())
                tau_res = float(
                    r_p.np.abs(
                        r_p.data.qfrc_bias[r_p.all_arm_dadr]
                        - r_p.nominal_gravity_bias()[r_p.all_arm_dadr]
                    ).max()
                )
                self.assertGreater(tau_res, 0.01)
                self.assertGreater(p_err, nom_err * 3.0)

        # Verify independent RNG stream: disabling arm_mass_bodies leaves object mass/friction/
        # damping/layout and odom/handeye draws bitwise identical.
        scene = room.load_scene("default", 11)
        r_with = mobile.MobileRobot(self.mj, scene, perturb="sim2real", seed=11)
        with patch.object(mobile.MobileRobot, "arm_mass_bodies", ()):
            r_without = mobile.MobileRobot(self.mj, scene, perturb="sim2real", seed=11)
        self.assertIsNone(r_without.effects.arm_mass)
        for gid, name in r_with.graspable.items():
            self.assertEqual(
                r_with.model.body(name).mass.tobytes(),
                r_without.model.body(name).mass.tobytes(),
            )
            self.assertEqual(
                r_with.model.geom_friction[gid].tobytes(),
                r_without.model.geom_friction[gid].tobytes(),
            )
        self.assertEqual(r_with.model.dof_damping.tobytes(), r_without.model.dof_damping.tobytes())
        self.assertEqual(r_with.effects.odom.est_pose, r_without.effects.odom.est_pose)
        self.assertEqual(r_with.effects.handeye.biases, r_without.effects.handeye.biases)

    def test_soft_finger_pad_compliance_live(self):
        r = self.robot(1, station="desk")
        m = r.model
        for gid in r.finger_geoms:
            self.assertEqual(int(m.geom_priority[gid]), room.FINGER_PAD_PRIORITY)
            r.np.testing.assert_allclose(m.geom_solref[gid], room.FINGER_PAD_MUJOCO_SOLREF, rtol=1e-6)
            r.np.testing.assert_allclose(m.geom_solimp[gid], room.FINGER_PAD_MUJOCO_SOLIMP, rtol=1e-6)
        for gid in r.palm_geoms:
            self.assertEqual(int(m.geom_priority[gid]), 0)
            self.assertGreater(float(m.geom_solref[gid, 0]), 0.0)
        book_gid = m.geom("book_1").id
        self.assertEqual(int(m.geom_priority[book_gid]), 0)
        self.assertGreater(float(m.geom_solref[book_gid, 0]), 0.0)

        # Compliant pads reduce first-step impact on book_1 well below the rigid ~4.33 N spike.
        book = r.data.body("book_1").xpos.tolist()
        self.move("right", [book[0], book[1], book[2] + 0.14])
        self.goal("grip", arm="right", action="close")
        res = self.goal(
            "move_ee",
            arm="right",
            pos=[book[0], book[1], book[2] - 0.01],
            stop_on_contact_n=1.0,
        )
        self.assertTrue(res["stopped_on_contact"])
        self.assertGreaterEqual(res["contact_n"], 1.0)
        self.assertLess(res["contact_n"], 3.0)
        pens = [
            -float(r.data.contact[i].dist)
            for i in range(r.data.ncon)
            if r.data.contact[i].geom1 in r.finger_geoms
            or r.data.contact[i].geom2 in r.finger_geoms
        ]
        self.assertTrue(pens)
        self.assertGreater(max(pens), 5e-5)

    def test_carpet_threshold_and_rolling_resistance_live(self):
        # Verify MuJoCo carpet geoms have condim=6, hard floor stays default condim=3,
        # driving onto the carpet raises no static_collision, and condim=6 rolling
        # resistance measurably increases steady-state wheel drive torque vs hard floor.
        scene = room.load_scene("room:r4_occluded_and_drawer_access", 0)
        scene["start"] = (0.0, -0.54, math.pi / 2)
        r = mobile.MobileRobot(self.mj, scene, perturb="nominal", seed=0)
        self.r = r
        self.driver = mobile.Driver(r)
        self.assertEqual(int(r.model.geom_condim[r.floor]), 3)
        r.np.testing.assert_allclose(
            r.wheel_brake_gain,
            room.WHEEL_BRAKE_STIFFNESS_NM_RAD / r.model.actuator_gainprm[r.wheels, 0],
            rtol=1e-9,
        )
        for name in room.CARPET_GEOM_NAMES:
            gid = r.model.geom(name).id
            self.assertEqual(int(r.model.geom_condim[gid]), 6)
            self.assertIn(gid, r.floor_geoms)

        # Enter carpet across south threshold, then drive straight on flat carpet top.
        self.goal("drive", forward_m=0.48, turn_rad=0.0)
        self.assertFalse(r.static_collision)
        self.assertAlmostEqual(
            float(r.chassis.xpos[2]), room.RADIUS + room.CARPET["threshold_height_m"], delta=0.001
        )
        r.start("drive", mobile.parse("drive", dict(forward_m=0.34, turn_rad=0.0)))
        goal = {"status": "executing"}
        carpet_taus = []
        for _ in range(int((r.duration + 1.5) / r.dt)):
            r.step(goal)
            elapsed = r.data.time - r.started
            if 0.5 <= elapsed <= r.duration - 1.0:
                carpet_taus.append(
                    0.5 * sum(abs(float(r.data.actuator_force[w])) for w in r.wheels)
                )
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertFalse(r.static_collision)

        # Compare against same straight drive on hard floor at desk station.
        scene_floor = room.load_scene("room:r4_occluded_and_drawer_access", 0)
        scene_floor["start"] = (0.65, -0.26, math.pi / 2)
        r_f = mobile.MobileRobot(self.mj, scene_floor, perturb="nominal", seed=0)
        r_f.start("drive", mobile.parse("drive", dict(forward_m=0.30, turn_rad=0.0)))
        goal_f = {"status": "executing"}
        floor_taus = []
        for _ in range(int((r_f.duration + 1.5) / r_f.dt)):
            r_f.step(goal_f)
            elapsed = r_f.data.time - r_f.started
            if 0.5 <= elapsed <= r_f.duration - 1.0:
                floor_taus.append(
                    0.5 * sum(abs(float(r_f.data.actuator_force[w])) for w in r_f.wheels)
                )
            if goal_f["status"] != "executing":
                break
        self.assertEqual(goal_f["status"], "succeeded", goal_f)
        self.assertGreater(
            sum(carpet_taus) / len(carpet_taus), (sum(floor_taus) / len(floor_taus)) * 4.0
        )

    def test_shatter_glass_opt_in_and_trigger_live(self):
        # 1. Default mode (shatter_glass=False): zero shard bodies, no shattered key.
        scene = room.load_scene("room:r4_occluded_and_drawer_access", 0)
        r_off = mobile.MobileRobot(self.mj, scene, perturb="nominal", seed=0)
        self.assertEqual(r_off.glass_rules, {})
        self.assertEqual(
            [r_off.model.body(i).name for i in range(r_off.model.nbody) if r_off.model.body(i).name.startswith("shard_")],
            [],
        )

        # 2. Opt-in mode: intact at rest does not false-trigger; violation logs truth first then shatters.
        runs = []
        for _ in range(2):
            log = io.StringIO()
            r = mobile.MobileRobot(self.mj, scene, log, perturb="nominal", seed=0, shatter_glass=True)
            for _ in range(25):
                r.step(None)
            cup_state = next(o for o in r.state()["objects"] if o["id"] == "glass_cup")
            self.assertNotIn("shattered", cup_state)
            self.assertEqual(r.shattered, set())

            # Shard masses sum to the original cup body mass.
            cup_mass = float(r.model.body("glass_cup").mass[0])
            shard_masses = [
                float(r.model.body(f"shard_glass_cup_{i}").mass[0]) for i in range(room.SHARD_COUNT)
            ]
            self.assertAlmostEqual(sum(shard_masses), cup_mass, places=5)

            # Drop fragile cup below FRAGILE_MIN_Z_M to trigger rules.rs breakage.
            body = r.model.body("glass_cup")
            qadr = int(r.model.jnt_qposadr[body.jntadr[0]])
            cup_gid = int(r.model.geom("glass_cup").id)
            orig_contype = int(r.model.geom_contype[cup_gid])
            orig_conaffinity = int(r.model.geom_conaffinity[cup_gid])
            r.data.qpos[qadr + 2] = 0.40
            r.mj.mj_forward(r.model, r.data)
            r.step(None)

            frames = [json.loads(line) for line in log.getvalue().splitlines()[1:]]
            trig = frames[-1]
            self.assertLess(trig["objects"]["glass_cup"]["pos"][2], room.FRAGILE_MIN_Z_M)
            self.assertIn("glass_cup", r.shattered)
            cup_after = next(o for o in r.state()["objects"] if o["id"] == "glass_cup")
            self.assertIs(cup_after.get("shattered"), True)

            # Original cup visual hidden (alpha=0) while rigid body keeps simulating normally.
            self.assertEqual(float(r.model.geom_rgba[cup_gid, 3]), 0.0)
            self.assertEqual(int(r.model.geom_contype[cup_gid]), orig_contype)
            self.assertEqual(int(r.model.geom_conaffinity[cup_gid]), orig_conaffinity)
            z_at_shatter = float(r.data.body("glass_cup").xpos[2])
            shard_snapshot = []
            for i in range(room.SHARD_COUNT):
                sname = f"shard_glass_cup_{i}"
                sgid = int(r.model.geom(sname).id)
                self.assertGreater(float(r.model.geom_rgba[sgid, 3]), 0.0)
                shard_snapshot.append(r.data.body(sname).xpos.tolist())

            # Stepping further lets both shards and the hidden cup body continue simulating.
            for _ in range(50):
                r.step(None)
                self.assertIsNone(r.collision())
                self.assertFalse(r.static_collision)
            self.assertLess(float(r.data.body("glass_cup").xpos[2]), z_at_shatter)
            runs.append(shard_snapshot)

        self.assertEqual(runs[0], runs[1])

    def test_guarded_move_ee_keeps_nominal_waypoint_count(self):
        """A 16.2 cm guarded move_ee stretches duration without inflating IK waypoints."""
        scene = room.load_scene("room:r4_occluded_and_drawer_access", 0)
        r = mobile.MobileRobot(self.mj, scene)
        p0 = r.fk("left", r.data.ctrl[r.arms["left"]["act"]])[0]
        target = (p0 + r.np.array([0.0, 0.0, -0.162])).tolist()

        r.start("move_ee", mobile.parse("move_ee", {"arm": "left", "pos": target, "quat_xyzw": [0, 0, 0, 1]}))
        normal_waypoints = len(r.plan)
        normal_duration = r.duration
        normal_end = r.plan[-1].copy()

        r.start(
            "move_ee",
            mobile.parse(
                "move_ee",
                {"arm": "left", "pos": target, "quat_xyzw": [0, 0, 0, 1], "stop_on_contact_n": 3.0},
            ),
        )
        self.assertEqual(len(r.plan), normal_waypoints)
        self.assertGreater(r.duration, normal_duration * 10.0)
        self.assertAlmostEqual(r.duration, 1.875 * 0.162 / mobile.g1.GUARDED_EE_SPEED, places=3)
        r.np.testing.assert_allclose(r.plan[-1], normal_end, atol=1e-9)
