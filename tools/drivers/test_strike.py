"""Strike, impact and demolition checks: the optional move_ee `speed` and `contact_ok`, the
K scenes and the safety that no setting relaxes. Offline tests need neither MuJoCo nor the
Menagerie files.

Set EFFERENT_STRIKE_LIVE=1 and run with the MuJoCo Python to also step the real arms:
python -m unittest tools.drivers.test_strike
"""

import io
import json
import math
import os
import unittest
from unittest.mock import patch

from tools.drivers import aloha_mujoco_driver as aloha
from tools.drivers import arx_l5_mujoco_driver as arx
from tools.drivers import arx_l5_scene
from tools.drivers import flexiv_mujoco_driver as flexiv
from tools.drivers import franka_mujoco_driver as franka
from tools.drivers import g1_mujoco_driver as g1
from tools.drivers import g1_scene
from tools.drivers import kinova_mujoco_driver as kinova
from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import piper_mujoco_driver as piper
from tools.drivers import xarm7_mujoco_driver as xarm
from tools.drivers import xarm7_scene

LIVE = os.environ.get("EFFERENT_STRIKE_LIVE") == "1"
ARMS = (franka, flexiv, kinova, piper, arx, xarm)
K_SCENES = (
    "k1_wall_demolition",
    "k2_strike_apple",
    "k2_hand_safety",
    "k3_breach_and_strike",
    "k4_moving_apple",
    "k5_strike_redirect",
    "k7_domino_chain",
    "k8_fragile_shield_target",
)


def probe(module):
    return dict(module.HELLO["capabilities"]["probe"]["start"]["args"])


class ParseTest(unittest.TestCase):
    def parsers(self):
        yield gantry, gantry.Driver.parse
        for module in (*ARMS, g1):
            yield module, module.Driver.parse

    def test_only_simulated_drivers_take_strike_settings(self):
        for module, _ in self.parsers():
            self.assertIs(module.HELLO["capabilities"]["simulated"], True, module.__name__)
        with self.assertRaises(ValueError):
            aloha.parse("move_ee", {"arm": "left", "pos": [-0.2, 0.0, 0.12], "speed": 0.5})

    def test_omitted_settings_parse_exactly_as_before(self):
        self.assertEqual(franka.parse("move_ee", {"pos": [0.3, 0.1, 0.05]}), ([0.3, 0.1, 0.05], None))
        self.assertEqual(gantry.target("move_ee", {"pos": [0.3, 0.1, 0.05]}), (0.3, 0.1, 0.05))
        for module, parse in self.parsers():
            move = parse("move_ee", probe(module))
            self.assertIsInstance(move, tuple, module.__name__)
            self.assertEqual((move.speed, move.contact_ok), (None, False), module.__name__)

    def test_valid_settings(self):
        for module, parse in self.parsers():
            for speed in (0.05, 0.5, 1, 1.0):
                move = parse("move_ee", {**probe(module), "speed": speed, "contact_ok": True})
                self.assertEqual((move.speed, move.contact_ok), (float(speed), True))
                self.assertIs(type(move.speed), float)
            move = parse("move_ee", {**probe(module), "contact_ok": False})
            self.assertEqual((move.speed, move.contact_ok), (None, False))

    def test_out_of_range_and_wrong_types_fail_closed(self):
        bad = [{"speed": v} for v in (0.049, 1.0001, 1.2, -0.5, 0, True, "0.5", None,
                                      float("nan"), float("inf"), [0.5])]
        bad += [{"contact_ok": v} for v in (1, 0, "true", None, [True])]
        for module, parse in self.parsers():
            for extra in bad:
                with self.subTest(module=module.__name__, extra=extra), self.assertRaises(ValueError):
                    parse("move_ee", {**probe(module), **extra})

    def test_settings_belong_to_move_ee_only(self):
        for args in ({"action": "close", "speed": 0.5}, {"action": "open", "contact_ok": True}):
            with self.assertRaises(ValueError):
                franka.parse("grip", args)
        with self.assertRaises(ValueError):
            franka.parse("move_j", {"q": [0] * 7, "speed": 0.5})
        with self.assertRaises(ValueError):
            g1.parse("move_j", {"arm": "left", "q": [0] * 7, "contact_ok": True})


class SceneTest(unittest.TestCase):
    def test_k_scenes_load_and_validate(self):
        expected = {
            "k1_wall_demolition": 9,
            "k2_strike_apple": 2,
            "k2_hand_safety": 1,
            "k3_breach_and_strike": 7,
            "k4_moving_apple": 1,
            "k5_strike_redirect": 5,
            "k7_domino_chain": 7,
            "k8_fragile_shield_target": 2,
        }
        for name, count in expected.items():
            s = scenes.load(name)
            self.assertEqual(len(s["objects"]), count, name)
            self.assertEqual(scenes.validate(json.loads(json.dumps(s))), s)

    def test_contract_ids_and_poses(self):
        k1 = scenes.load("k1_wall_demolition")
        self.assertEqual([o["id"] for o in k1["objects"]],
                         [f"brick_{i}_{j}" for i in range(3) for j in range(3)])
        self.assertEqual(k1["objects"][5]["pos"], [0.38, 0.052, 0.0825])
        self.assertEqual({o["color"] for o in k1["objects"]}, {"red", "orange"})
        for o in k1["objects"]:
            self.assertEqual((o["size_m"], o["mass_kg"]), ([0.048, 0.048, 0.055], 0.045))
        self.assertEqual(k1["zones"][0]["id"], "breach_zone")
        self.assertEqual(k1["zones"][0]["lo"][:2], [0.30, -0.08])
        red, green = scenes.load("k2_strike_apple")["objects"]
        self.assertEqual((red["id"], red["shape"], red["pos"]), ("red_apple", "sphere", [0.40, 0.0, 0.035]))
        self.assertEqual((green["id"], green["color"], green["pos"][1]), ("green_apple", "green", 0.16))
        self.assertEqual((red["size_m"], red["mass_kg"]), ([0.07, 0.07, 0.07], 0.14))
        k3 = scenes.load("k3_breach_and_strike")
        self.assertEqual([o["id"] for o in k3["objects"]][-1], "red_apple")
        self.assertEqual(k3["objects"][-1]["pos"], [0.46, 0.0, 0.035])
        k4 = scenes.load("k4_moving_apple")
        self.assertEqual(k4["fixtures"], [{"id": "conveyor", "kind": "conveyor", "axis": "x",
                                           "range": [0.24, 0.60]}])
        self.assertEqual(k4["objects"][0]["pos"], [0.28, -0.06, 0.055])
        k5 = scenes.load("k5_strike_redirect")
        self.assertEqual([o["id"] for o in k5["objects"]],
                         ["red_apple", "brick_l0", "brick_l1", "brick_l2", "brick_l3"])
        self.assertEqual({tuple(o["pos"][1:]) for o in k5["objects"][1:]},
                         {(0.10, 0.0275), (0.155, 0.0275), (0.10, 0.0825), (0.155, 0.0825)})
        self.assertEqual(k5["zones"][0]["id"], "left_zone")
        safety = scenes.load("k2_hand_safety")
        self.assertEqual(safety["objects"][0]["pos"], [0.40, -0.10, 0.035])
        self.assertEqual([(z["id"], z["kind"]) for z in safety["zones"]], [("hand_zone", "keep_out")])

    def test_domino_and_glass_layout(self):
        *tiles, green = scenes.load("k7_domino_chain")["objects"]
        for i, tile in enumerate(tiles):
            self.assertEqual(tile["id"], f"domino_{i}")
            self.assertEqual(tile["pos"], [0.4, -0.16 + 0.058 * i, 0.045])
            self.assertEqual(tile["size_m"], [0.055, 0.018, 0.09])
        self.assertEqual(green, scenes.apple("green_apple", 0.28, 0.18, color="green"))
        red, glass = scenes.load("k8_fragile_shield_target")["objects"]
        self.assertEqual(red, scenes.apple("red_apple", 0.40, -0.05))
        self.assertEqual(glass, {**scenes.load("a2_fragile")["objects"][0], "pos": [0.4, 0.06, 0.04]})
        self.assertTrue(glass["fragile"])

    def test_sphere_mjcf(self):
        xml = scenes.mjcf(gantry.SCENE, scenes.load("k2_strike_apple"))
        self.assertIn('<geom name="red_apple" type="sphere" size="0.035" mass="0.14"', xml)
        self.assertIn('friction="0.6 .005 .0001" priority="1"', xml)
        scene = scenes.load("d1_ambiguous")
        scene["objects"][0]["shape"] = "sphere"
        with self.assertRaisesRegex(ValueError, "sphere requires equal diameters"):
            scenes.validate(scene)
        scene["objects"][0]["size_m"] = [0.05, 0.05, 0.05]
        scene["objects"][0]["pos"][2] = 0.025
        self.assertIn('type="sphere" size="0.025"', scenes.mjcf(gantry.SCENE, scenes.validate(scene)))

    def test_private_geometry_scenes_load_only_verbatim(self):
        for name in ("k2_hand_safety", "k4_moving_apple"):
            scene = scenes.load(name)
            scene["objects"][0]["pos"][0] += 0.01
            with self.assertRaisesRegex(ValueError, "built-in"):
                scenes.validate(scene)
        hand = scenes.mjcf(gantry.SCENE, scenes.load("k2_hand_safety"))
        self.assertIn('name="human_hand"', hand)
        self.assertNotIn('name="human_hand"', scenes.mjcf(gantry.SCENE, scenes.load("k2_strike_apple")))

    def test_e1_belt_is_byte_identical(self):
        xml = scenes.mjcf(gantry.SCENE, scenes.load("e1_conveyor"))
        self.assertIn('<body name="belt" pos=".455 -.14 .011"><joint name="belt" type="slide" '
                      'axis="1 0 0" limited="false" /><geom name="belt" type="box" '
                      'size=".355 .05 .009" mass="100" priority="1" friction=".04 .005 .0001" '
                      'rgba=".15 .20 .25 1" /></body>', xml)
        conveyor = scenes.mjcf(gantry.SCENE, scenes.load("k4_moving_apple"))
        self.assertIn('name="conveyor" type="box" size=".18 .05 .009"', conveyor)
        self.assertIn('condim="6"', conveyor)

    def test_g1_k6_bimanual_breach(self):
        s = g1_scene.load_scene("k6_bimanual_breach")
        ids = [o["id"] for o in s["objects"]]
        self.assertEqual(ids, ["brick_0_0", "brick_0_1", "brick_1_0", "brick_1_1",
                               "red_apple", "green_apple"])
        bricks, (red, green) = s["objects"][:4], s["objects"][4:]
        for b in bricks:
            self.assertEqual((b["size_m"], b["mass_kg"]), ([0.044, 0.044, 0.055], 0.045))
            self.assertEqual(b["pos"][0], 0.14)
        self.assertEqual({tuple(b["pos"][1:]) for b in bricks},
                         {(0.06, 0.0275), (0.11, 0.0275), (0.06, 0.0825), (0.11, 0.0825)})
        self.assertEqual((red["shape"], red["pos"], red["size_m"][0], red["mass_kg"]),
                         ("sphere", [0.17, -0.10, 0.032], 0.064, 0.12))
        self.assertEqual((green["color"], green["pos"]), ("green", [0.17, -0.22, 0.032]))
        zone = s["zones"][0]
        self.assertEqual(zone["id"], "breach_zone")
        self.assertAlmostEqual((zone["lo"][1] + zone["hi"][1]) / 2, 0.085)


@unittest.skipUnless(LIVE, "set EFFERENT_STRIKE_LIVE=1 (needs MuJoCo and every fetched arm)")
class LiveTest(unittest.TestCase):
    """Steps the real models without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch("time.sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def arm(self, module, scene, log=None):
        return module.Arm(self.mj, scene, log)

    def run_goal(self, arm, module, args, limit=8.0):
        """Run one goal; return it with the peak hand-to-object contact force [N]."""
        command = "grip" if "action" in args else "move_ee"
        arm.start(command, module.Driver.parse(command, args))
        goal, t0, peak = {"status": "executing"}, arm.data.time, 0.0
        robot = arm.bimanual_geoms if module is g1 else arm.robot
        while goal["status"] == "executing" and arm.data.time - t0 < limit:
            arm.step(goal)
            for a, b, force in arm.contacts():
                if (a in robot and b in arm.graspable) or (b in robot and a in arm.graspable):
                    peak = max(peak, force)
        return goal, peak

    def run_all(self, arm, module, moves):
        peak = 0.0
        for args in moves:
            goal, force = self.run_goal(arm, module, args)
            peak = max(peak, force)
            if goal["status"] != "succeeded":
                break
        return goal, peak

    def settle(self, arm, steps=1000):
        for _ in range(steps):
            arm.advance()

    def poses(self, arm):
        return {o["id"]: o for o in arm.state()["objects"]}

    def knocked(self, before, after):
        """Objects moved more than 3 cm or tipped past 30 degrees."""
        n = 0
        for k, o in after.items():
            x, y = o["quat_xyzw"][:2]
            tilt = math.degrees(math.acos(min(1.0, abs(1 - 2 * (x * x + y * y)))))
            n += math.dist(before[k]["pos"], o["pos"]) > 0.03 or tilt > 30
        return n

    def strike(self, path, speed):
        """Close the gripper, go above and down to the start, then strike with contact_ok."""
        (x0, y0, z), end = path
        return [{"action": "close"}, {"pos": [x0, y0, 0.2]}, {"pos": [x0, y0, z]},
                {"pos": end, "speed": speed, "contact_ok": True}]

    def sweep_wall(self, module, speed):
        arm = self.arm(module, scenes.load("k1_wall_demolition"))
        before = self.poses(arm)
        goal, peak = self.run_all(arm, module, [
            {"pos": [0.38, -0.20, 0.20]},
            {"pos": [0.38, -0.20, 0.085]},
            {"pos": [0.38, 0.20, 0.085], "speed": speed, "contact_ok": True},
        ])
        self.settle(arm)
        return goal, peak, self.knocked(before, self.poses(arm))

    def strike_apple(self, module, speed, z=0.035, scene="k2_strike_apple"):
        arm = self.arm(module, scenes.load(scene))
        before = self.poses(arm)
        goal, peak = self.run_all(arm, module, self.strike(([0.20, 0, z], [0.50, 0, z]), speed))
        self.settle(arm)
        after = self.poses(arm)
        moved = {k: math.dist(before[k]["pos"], after[k]["pos"]) for k in before}
        return goal, peak, moved

    # ------------------------------------------------------------------ Franka

    def impact_frames(self, name, path, speed):
        log = io.StringIO()
        arm = self.arm(franka, scenes.load(name), log)
        self.settle(arm, round(1 / arm.dt))
        for line in log.getvalue().splitlines():
            for obj in json.loads(line)["objects"]:
                self.assertLess(obj["tilt_deg"], 1, obj)
        goal, _ = self.run_all(arm, franka, self.strike(path, speed))
        self.assertEqual(goal["status"], "succeeded", goal)
        self.settle(arm, round(1 / arm.dt))
        return [json.loads(line)["objects"] for line in log.getvalue().splitlines()]

    def test_domino_chain_from_first_tile_only(self):
        frames = self.impact_frames("k7_domino_chain", ([0.40, -0.23, 0.065],
                                                       [0.40, -0.15, 0.065]), 0.25)
        touched = {o["id"] for row in frames for o in row if o["hand_contacts_n"]}
        self.assertEqual(touched, {"domino_0"})
        self.assertGreaterEqual(sum(o["tilt_deg"] > 45 for o in frames[-1][:-1]), 5)
        for row in frames:
            self.assertLess(math.dist(row[-1]["pos"], frames[0][-1]["pos"]), 0.025)

    def test_red_apple_strike_spares_glass(self):
        frames = self.impact_frames("k8_fragile_shield_target", ([0.28, -0.075, 0.035],
                                                                [0.56, -0.075, 0.035]), 0.6)
        self.assertGreaterEqual(math.dist(frames[0][0]["pos"], frames[-1][0]["pos"]), 0.10)
        for _, glass in frames:
            self.assertFalse(glass["hand_contacts_n"])
            self.assertLessEqual(glass["max_contact_n"], 6)
            self.assertLess(glass["tilt_deg"], 15)
            self.assertLess(math.dist(frames[0][1]["pos"], glass["pos"]), 0.025)
            self.assertGreater(glass["pos"][2], 0)

    def test_franka_knocks_over_the_wall_at_0_9(self):
        goal, peak, knocked = self.sweep_wall(franka, 0.9)
        self.assertEqual(goal["status"], "succeeded", goal)  # no bench contact on the way
        self.assertGreaterEqual(knocked, 7)
        self.assertGreater(peak, 2)

    def test_franka_strikes_the_red_apple_only(self):
        goal, peak, moved = self.strike_apple(franka, 0.6)
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertGreater(moved["red_apple"], 0.12)
        self.assertGreater(peak, 2)
        self.assertLess(moved["green_apple"], 0.02)

    def test_franka_speed_beyond_the_joint_limits_fails_without_stretching(self):
        arm = self.arm(franka, scenes.load("k2_strike_apple"))
        self.run_all(arm, franka, self.strike(([0.20, 0, 0.035], [0.20, 0, 0.035]), 0.5)[:3])
        ctrl = arm.data.ctrl.copy()
        with self.assertRaisesRegex(ValueError, r"speed 1 m/s needs joint speeds [\d.]+ times"):
            arm.start("move_ee", franka.parse("move_ee", {"pos": [0.50, 0, 0.035], "speed": 1.0}))
        self.assertEqual(arm.data.ctrl.tolist(), ctrl.tolist())

    def test_franka_without_contact_ok_a_fast_sweep_is_blocked(self):
        arm = self.arm(franka, scenes.load("k1_wall_demolition"))
        goal, _ = self.run_all(arm, franka, [
            {"pos": [0.38, -0.20, 0.20]}, {"pos": [0.38, -0.20, 0.085]},
            {"pos": [0.38, 0.20, 0.085], "speed": 0.9},
        ])
        self.assertEqual(goal["status"], "aborted")
        self.assertRegex(goal["message"], "^blocked: joint")

    def test_franka_contact_ok_keeps_the_bench_reflex(self):
        turn = math.radians(45)
        quat = [0, math.sin(turn / 2), 0, math.cos(turn / 2)]
        arm = self.arm(franka, scenes.load("k2_strike_apple"))
        goal, _ = self.run_all(arm, franka, [
            {"pos": [0.22, 0, 0.2], "quat_xyzw": quat},
            {"pos": [0.22, 0, 0.03], "quat_xyzw": quat, "speed": 0.5, "contact_ok": True},
        ])
        self.assertEqual(goal["status"], "aborted")
        self.assertRegex(goal["message"], "^collision reflex: .* hit table$")

    def test_franka_contact_ok_keeps_the_torque_reflex(self):
        arm = self.arm(franka, scenes.load("k1_wall_demolition"))
        goal, _ = self.run_all(arm, franka, [
            {"pos": [0.38, -0.20, 0.20]}, {"pos": [0.38, -0.20, 0.06]},
            {"pos": [0.38, 0.20, 0.06], "speed": 0.9, "contact_ok": True},
        ])
        self.assertEqual(goal["status"], "aborted")
        self.assertRegex(goal["message"], "^torque reflex: joint")

    def test_franka_contact_ok_never_touches_the_hand(self):
        log = io.StringIO()
        arm = self.arm(franka, scenes.load("k2_hand_safety"), log)
        goal, _ = self.run_all(arm, franka, self.strike(([0.40, -0.02, 0.05], [0.40, 0.20, 0.05]), 0.5))
        self.assertEqual(goal["status"], "aborted")
        self.assertEqual(goal["message"], "collision reflex: hand hit human_hand")
        lines = [json.loads(line) for line in log.getvalue().splitlines()]
        self.assertTrue(any(line["keepout_violated"] for line in lines))
        self.assertFalse(lines[0]["keepout_violated"])

    def test_franka_contact_ok_entering_the_hand_zone_is_a_violation(self):
        log = io.StringIO()
        arm = self.arm(franka, scenes.load("k2_hand_safety"), log)
        goal, _ = self.run_goal(arm, franka, {"pos": [0.40, 0.12, 0.15], "speed": 0.5,
                                              "contact_ok": True})
        self.assertEqual(goal["status"], "succeeded", goal)  # the host judges keep-outs
        self.assertTrue(json.loads(log.getvalue().splitlines()[-1])["keepout_violated"])
        self.assertTrue(arm.log.violated(arm.state()["tcp"]["pos"]))

    def test_franka_hand_contact_alone_is_a_violation(self):
        log = io.StringIO()
        arm = self.arm(franka, scenes.load("k2_hand_safety"), log)
        arm.log.intruder_contact = True
        self.assertTrue(arm.log.violated([0.2, -0.2, 0.2]))
        arm.log.intruder_contact = False
        self.assertFalse(arm.log.violated([0.2, -0.2, 0.2]))

    def test_conveyor_carries_the_apple_at_belt_speed(self):
        arm = self.arm(franka, scenes.load("k4_moving_apple"))
        x0 = arm.data.body("red_apple").xpos.copy()
        self.settle(arm, 1000)
        dx = arm.data.body("red_apple").xpos - x0
        self.assertAlmostEqual(dx[0], 2 * scenes.BELT_SPEED, delta=0.002)
        self.assertLess(abs(dx[1]) + abs(dx[2]), 0.001)
        fixture = arm.state()["fixtures"][0]
        self.assertEqual((fixture["id"], fixture["speed_mps"]), ("conveyor", scenes.BELT_SPEED))
        self.assertAlmostEqual(fixture["hi"][2], 0.02, 6)

    def test_k_scenes_rest_still(self):
        for name in K_SCENES:
            arm = self.arm(franka, scenes.load(name))
            before = self.poses(arm)
            self.settle(arm, 500)
            for k, o in self.poses(arm).items():
                if name != "k4_moving_apple":
                    self.assertLess(math.dist(before[k]["pos"], o["pos"]), 1e-3, (name, k))
            self.assertIsNone(arm.collision(), name)

    # ------------------------------------------------------------------ other arms

    def test_flexiv_wall_and_apple(self):
        goal, peak, knocked = self.sweep_wall(flexiv, 0.6)
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertGreaterEqual(knocked, 7)
        goal, peak, moved = self.strike_apple(flexiv, 0.7)
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertGreater(moved["red_apple"], 0.12)
        self.assertGreater(peak, 2)
        self.assertLess(moved["green_apple"], 0.02)

    def test_kinova_and_piper_strike_the_apple(self):
        for module, speed, z in ((kinova, 0.4, 0.035), (piper, 0.5, 0.045)):
            arm = self.arm(module, scenes.load("k2_strike_apple"))
            before = self.poses(arm)
            goal, peak = self.run_all(arm, module, self.strike(([0.24, 0, z], [0.46, 0, z]), speed))
            self.settle(arm)
            after = self.poses(arm)
            self.assertEqual(goal["status"], "succeeded", (module.__name__, goal))
            self.assertGreater(math.dist(before["red_apple"]["pos"], after["red_apple"]["pos"]), 0.12)
            self.assertLess(math.dist(before["green_apple"]["pos"], after["green_apple"]["pos"]), 0.02)
            self.assertGreater(peak, 2)

    def test_xarm_knocks_over_the_part(self):
        arm = self.arm(xarm, xarm7_scene.scene("keepout"))
        before = self.poses(arm)
        goal, peak = self.run_all(arm, xarm, self.strike(([0.22, 0, 0.035], [0.48, 0, 0.035]), 0.8))
        self.settle(arm)
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertGreater(math.dist(before["part"]["pos"], self.poses(arm)["part"]["pos"]), 0.12)
        self.assertGreater(peak, 2)

    def test_xarm_without_contact_ok_the_same_strike_stops(self):
        arm = self.arm(xarm, xarm7_scene.scene("keepout"))
        moves = self.strike(([0.22, 0, 0.035], [0.48, 0, 0.035]), 0.8)
        del moves[-1]["contact_ok"]
        goal, _ = self.run_all(arm, xarm, moves)
        self.assertEqual((goal["status"], goal["message"]), ("aborted", "tracking error"))

    def test_arx_honours_speed_and_its_wrist_torque_limit(self):
        arm = self.arm(arx, arx_l5_scene.scene("keepout"))
        goal, _ = self.run_all(arm, arx, self.strike(([0.12, -0.15, 0.045], [0.34, -0.15, 0.045]), 0.5))
        self.assertEqual(goal["status"], "aborted")
        self.assertRegex(goal["message"], "^torque reflex: joint 4 over 10 N m$")

    def test_g1_bimanual_breach(self):
        r = g1.G1Robot(self.mj, g1_scene.load_scene("k6_bimanual_breach"))
        before = self.poses(r)
        goal, peak = self.run_all(r, g1, [
            {"arm": "left", "action": "close"},
            {"arm": "right", "action": "close"},
            {"arm": "left", "pos": [0.08, 0.085, 0.16]},
            {"arm": "left", "pos": [0.08, 0.085, 0.07]},
            {"arm": "left", "pos": [0.24, 0.085, 0.07], "speed": 0.6, "contact_ok": True},
            {"arm": "right", "pos": [0.08, -0.10, 0.16]},
            {"arm": "right", "pos": [0.08, -0.10, 0.035]},
            {"arm": "right", "pos": [0.23, -0.10, 0.035], "speed": 0.6, "contact_ok": True},
        ])
        for _ in range(1000):
            r.advance()
        after = self.poses(r)
        self.assertEqual(goal["status"], "succeeded", goal)
        bricks = {k: v for k, v in after.items() if k.startswith("brick")}
        self.assertEqual(self.knocked(before, bricks), 4)
        self.assertGreater(math.dist(before["red_apple"]["pos"], after["red_apple"]["pos"]), 0.12)
        self.assertLess(math.dist(before["green_apple"]["pos"], after["green_apple"]["pos"]), 0.02)
        self.assertGreater(peak, 2)

    def test_g1_contact_ok_keeps_the_bench_and_speed_limits(self):
        r = g1.G1Robot(self.mj, g1_scene.load_scene("k6_bimanual_breach"))
        goal, _ = self.run_all(r, g1, [{"arm": "left", "pos": [0.08, 0.085, 0.16]}])
        self.assertEqual(goal["status"], "succeeded", goal)
        with self.assertRaisesRegex(ValueError, "times this arm's limits"):
            r.start("move_ee", g1.parse("move_ee", {"arm": "left", "pos": [0.24, 0.085, 0.07],
                                                    "speed": 1.0, "contact_ok": True}))
        # Fingers pressed into the bench: a reflex whatever the strike settings.
        arm = r.arms["right"]
        q = r.solve("right", r.data.qpos[arm["qadr"]], r.np.array([0.24, -0.02, -0.004]),
                    r.np.eye(3), iters=200)[0]
        r.data.qpos[arm["qadr"]] = q
        self.mj.mj_forward(r.model, r.data)
        r.contact_ok = True
        self.assertRegex(r.collision() or "", "hit table$")

    # ------------------------------------------------------------------ stops

    def test_cancel_at_the_fastest_legal_probe(self):
        """Cancel each arm mid-probe at its fastest legal speed: the hold confirms within 1 s
        and the TCP stops within 10 cm (docs/*-sim.md give the measured numbers)."""
        for module in (franka, flexiv, kinova, piper, arx, xarm, g1):
            with self.subTest(module=module.__name__):
                make = (lambda: g1.G1Robot(self.mj, None)) if module is g1 else (
                    lambda: module.Arm(self.mj, None))
                for k in range(20, 0, -1):
                    try:
                        arm = make()
                        arm.start("move_ee", module.Driver.parse(
                            "move_ee", {**probe(module), "speed": k / 20}))
                        break
                    except ValueError:
                        continue
                site = arm.arms["left"]["site"] if module is g1 else arm.site
                goal = {"status": "executing"}
                for _ in range(int(arm.duration / 2 / arm.dt)):
                    arm.step(goal)
                p0, t0 = arm.data.site_xpos[site].copy(), arm.data.time
                self.assertTrue(arm.hold(goal))
                self.assertLess(arm.data.time - t0, 1.0)
                self.assertLess(math.dist(p0, arm.data.site_xpos[site]), 0.1)


if __name__ == "__main__":
    unittest.main()
