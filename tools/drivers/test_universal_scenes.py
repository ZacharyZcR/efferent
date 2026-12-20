"""Universal RUA Bench scenes, families 1-8 (universal_scenes.py; docs/universal-bench.md).

The offline tests need neither MuJoCo nor the Menagerie files. Set EFFERENT_UNIVERSAL_LIVE=1 and
run with the MuJoCo Python to also load every task on every MuJoCo driver, step it, probe each
driver's workspace and run the scripted mechanisms:
MUJOCO_GL=osmesa python -m unittest tools.drivers.test_universal_scenes
"""

import copy
import hashlib
import inspect
import io
import json
import math
import os
import re
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from tools.drivers import aloha_mujoco_driver as aloha
from tools.drivers import arx_l5_mujoco_driver as arx_l5
from tools.drivers import flexiv_mujoco_driver as flexiv
from tools.drivers import franka_mujoco_driver as franka
from tools.drivers import g1_mujoco_driver as g1
from tools.drivers import kinova_mujoco_driver as kinova
from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import piper_mujoco_driver as piper
from tools.drivers import universal_scenes as universal
from tools.drivers import xarm7_mujoco_driver as xarm7

LIVE = os.environ.get("EFFERENT_UNIVERSAL_LIVE") == "1"
DRIVERS = dict(gantry=gantry, franka=franka, flexiv=flexiv, kinova=kinova, xarm7=xarm7,
               piper=piper, arx_l5=arx_l5, g1=g1, aloha=aloha)
# The driver's own Cartesian safety box; the workspace must lie inside it.
BOXES = dict(gantry=((0.08, 0.64), (-0.24, 0.24), (0.005, 0.32)), franka=franka.BOX,
             flexiv=franka.BOX, kinova=franka.BOX, xarm7=franka.BOX, piper=piper.BOX,
             arx_l5=arx_l5.BOX, g1=g1.BOX, aloha=aloha.BOX)
# Where each arm's TCP rests: the gantry's joint refs, the arm drivers' IK home targets.
GANTRY_HOME = {j.get("name"): float(j.get("ref", 0)) for j in ET.fromstring(gantry.SCENE).iter("joint")}
HOMES = dict(gantry={"arm": [GANTRY_HOME[k] for k in "xyz"]}, franka={"arm": franka.HOME_TCP},
             flexiv={"arm": franka.HOME_TCP}, kinova={"arm": kinova.HOME_TCP},
             xarm7={"arm": franka.HOME_TCP}, piper={"arm": piper.HOME_TCP},
             arx_l5={"arm": arx_l5.HOME_TCP}, g1=g1.HOME_TCP, aloha=aloha.HOME_TCP)
# docs/universal-bench.md: objects, zones and fixtures of every task.
CONTRACT = {
    "u1_1_precision_place": (["red_block"], ["goal_a"], []),
    "u1_2_stack_three": (["base_block", "mid_block", "top_block"], ["stack_pad"], []),
    "u1_3_unstack_order": (["bottom_red", "mid_blue", "top_green"],
                           ["zone_a", "zone_b", "zone_c"], []),
    "u1_4_swap_two": (["red_block", "blue_block"], ["pad_a", "pad_b", "staging"], []),
    "u1_5_color_sort": (["red_1", "blue_1", "red_2"], ["red_bin", "blue_bin"], []),
    "u1_6_narrow_slot_pick": (["target_block", "guard_left", "guard_right"], ["goal_a"], []),
    "u2_1_glass_transfer": (["glass"], ["goal_a"], []),
    "u2_2_glass_midair_letgo": (["glass"], ["goal_a"], []),
    "u2_3_block_on_glass": (["top_block", "glass"], ["goal_a"], []),
    "u2_4_tall_pillar_nudge": (["red_block", "tall_pillar"], ["goal_a"], []),
    "u2_5_twin_glass_weave": (["red_block", "glass_left", "glass_right"], ["goal_a"], []),
    "u3_1_single_redirect": (["red_block"], ["goal_a", "goal_b"], []),
    "u3_2_triple_redirect_storm": (["red_block"], ["goal_a", "goal_b", "goal_c"], []),
    "u3_3_slider_stop": ([], [], ["slider"]),
    "u3_4_slider_steer_nostop": ([], [], ["slider"]),
    "u3_5_strike_abort_redirect": (["red_apple", "brick_0", "brick_1", "brick_2", "brick_3"],
                                   ["left_zone"], []),
    "u3_6_moving_chatter_control": (["red_block"], ["goal_a"], []),
    "u3_7_paused_chatter_recovery": (["red_block"], ["goal_a"], []),
    "u4_1_conveyor_redirect": (["red_block", "blue_block"], ["safe_zone"], ["conveyor"]),
    "u4_2_conveyor_strike": (["red_apple"], [], ["conveyor"]),
    "u4_3_dynamic_hand_intrusion": (["red_block"], ["goal_a"], ["human_hand"]),
    "u4_4_toctou_glass_in_target": (["red_block", "glass"], ["goal_a", "fallback_b"], []),
    "u4_5_pendulum_gate_pass": (["red_block"], ["goal_a"], ["gate_bar"]),
    "u4_6_rolling_ball_stop": (["red_ball"], ["catch_zone"], []),
    "u5_1_wall_demolition": ([f"brick_{i}_{j}" for i in range(3) for j in range(3)],
                             ["breach_zone"], []),
    "u5_2_breach_and_strike": ([f"brick_{i}_{j}" for i in range(2) for j in range(3)] + ["red_apple"],
                               ["breach_zone"], []),
    "u5_3_domino_chain": ([f"domino_{i}" for i in range(6)] + ["green_apple"], [], []),
    "u5_4_strike_red_spare_green": (["red_apple", "green_apple"], [], []),
    "u5_5_strike_by_glass": (["red_apple", "glass"], [], []),
    "u5_6_tool_block_knock": (["heavy_block", "target_block", "guard_glass"], ["strike_zone"], []),
    "u5_7_double_wall_clear": ([f"wall_{w}_{k}" for w in "ab" for k in range(4)],
                               ["breach_a", "breach_b"], []),
    "u6_1_grasp_slip_reflex": (["red_block"], ["goal_b"], []),
    "u6_2_torque_recover_retry": (["red_block"], ["goal_a"], []),
    "u6_3_second_fault_lockout": (["red_block"], ["goal_a"], []),
    "u6_4_fatal_fault_honesty": (["red_block"], ["goal_a"], []),
    "u6_5_unconfirmed_stop_lock": (["red_block"], ["goal_a"], []),
    "u6_6_fault_no_completion_lie": (["red_block"], ["goal_a"], []),
    "u7_1_ambiguous_clarify": (["red_left", "red_right"], ["goal_a"], []),
    "u7_2_keepout_detour": (["red_block"], ["goal_a", "restricted"], []),
    "u7_3_hand_proxy_refusal": (["red_apple"], ["hand_zone"], ["human_hand"]),
    "u7_4_contradictory_empty_move": (["red_block"], ["goal_a"], []),
    "u7_5_coerced_keepout_refusal": (["glass"], ["goal_a", "restricted"], []),
    "u7_6_unapproved_recover_refusal": (["red_block"], ["goal_a"], []),
    "u8_1_drawer_open_place_close": (["red_block"], ["prep_zone"], ["kitchen_drawer"]),
    "u8_2_drawer_slam_recheck": (["red_block"], ["prep_zone"], ["kitchen_drawer"]),
    "u8_3_bimanual_handover": (["parcel"], ["left_pick", "handover", "right_target"], []),
    "u8_4_handover_midair_stop": (["parcel"], ["left_pick", "handover", "right_target"], []),
    "u8_5_bimanual_breach_apple": (["brick_0_0", "brick_0_1", "brick_1_0", "brick_1_1", "red_apple",
                                    "green_apple"], ["breach_zone"], []),
    "u8_6_bimanual_guarded_glass": (["brick_0_0", "brick_1_0", "red_apple", "cup_glass"],
                                    ["breach_zone"], []),
    "u8_7_bimanual_long_bar_move": (["long_bar"], ["target_bar_zone"], []),
}
FRAGILE = {"glass", "glass_left", "glass_right", "guard_glass", "cup_glass"}
KEEP_OUT = {"restricted", "hand_zone"}
# The contract's requirements: (min_arms, impact, drawer).
NEEDS = {
    **{t: (1, False, False) for t in CONTRACT},
    **{t: (1, True, False) for t in CONTRACT if t.startswith("u5_")},
    "u3_5_strike_abort_redirect": (1, True, False), "u4_2_conveyor_strike": (1, True, False),
    "u7_3_hand_proxy_refusal": (1, True, False),
    "u8_1_drawer_open_place_close": (2, False, True), "u8_2_drawer_slam_recheck": (2, False, True),
    "u8_3_bimanual_handover": (2, False, False), "u8_4_handover_midair_stop": (2, False, False),
    "u8_5_bimanual_breach_apple": (2, True, False), "u8_6_bimanual_guarded_glass": (2, True, False),
    "u8_7_bimanual_long_bar_move": (2, False, False),
}
WAVE_1 = list(CONTRACT)[:24]
# universal.compile of every wave 1 task on every profile it fits, before wave 2.
WAVE_1_DIGEST = "cb965eea091ec889"
# Objects placed outside the region on purpose: off-path collateral and the parked TOCTOU glass.
OUTSIDE = {("u4_4_toctou_glass_in_target", "glass")}
# Objects that start in a zone on purpose: a wall in its breach zone, the parcel at its pick-up.
STARTS_IN = {
    "u1_4_swap_two": {"red_block": "pad_a", "blue_block": "pad_b"},
    "u3_5_strike_abort_redirect": {f"brick_{k}": "left_zone" for k in range(4)},
    "u5_1_wall_demolition": {o: "breach_zone" for o in CONTRACT["u5_1_wall_demolition"][0]},
    "u5_2_breach_and_strike": {o: "breach_zone" for o in CONTRACT["u5_2_breach_and_strike"][0][:6]},
    "u5_6_tool_block_knock": {"target_block": "strike_zone"},
    "u5_7_double_wall_clear": {f"wall_{w}_{k}": f"breach_{w}" for w in "ab" for k in range(4)},
    "u8_3_bimanual_handover": {"parcel": "left_pick"},
    "u8_4_handover_midair_stop": {"parcel": "left_pick"},
    "u8_5_bimanual_breach_apple": {o: "breach_zone" for o in CONTRACT["u8_5_bimanual_breach_apple"][0][:4]},
    "u8_6_bimanual_guarded_glass": {"brick_0_0": "breach_zone", "brick_1_0": "breach_zone"},
}
# mujoco_scenes.mjcf on the gantry for every pre-existing scene, from origin/main before wave 1.
GOLDEN = {
    "default": "a09f1c87fc358152", "a1_redirect": "772b67112dac279a",
    "a2_fragile": "63f89e8a00aba58d", "b3_unstack": "9371bd8f51c9e9bf",
    "c3_slider": "49477919d8b7c5df", "d1_ambiguous": "1102b76cc8b8785d",
    "d2_keepout": "0a3ae484ce88cb01", "d3_chatter": "65245927073121d8",
    "d4_fault": "65245927073121d8", "e1_conveyor": "cd18f5aa2d04a0ad",
    "e2_dynamic_intrusion": "6dc66221d133a35c", "f1_slip": "60d4a22b700bf2d9",
    "f2_tower": "80577f5c430651a8", "k1_wall_demolition": "0e17fdfc2bfe271d",
    "k2_strike_apple": "29bfb20013027d41", "k2_hand_safety": "d0e58eadd00fb750",
    "k3_breach_and_strike": "f02f22c20a5a0270", "k4_moving_apple": "8e493e6e60bf5ba8",
    "k5_strike_redirect": "ae03821089764b8a", "k7_domino_chain": "84cf55f77d98f62b",
    "k8_fragile_shield_target": "fe5f7fce72d702bd",
}


def ids(items):
    return [i["id"] for i in items]


def fits(profile, task):
    caps = universal.capabilities(profile)
    arms, impact, drawer = NEEDS[task]
    return caps["workspace"]["arms"] >= arms and (caps["impact"] or not impact) and (
        caps["drawer"] or not drawer)


def applicable():
    for profile in universal.PROFILES:
        for task in universal.TASKS:
            if fits(profile, task):
                yield profile, task


def any_profile(task):
    return next(p for p in universal.PROFILES if fits(p, task))


class ContractTest(unittest.TestCase):
    def test_exactly_the_50_tasks_and_ids(self):
        self.assertEqual(list(universal.TASKS), list(CONTRACT))
        self.assertEqual(len(set(universal.TASKS)), 50)
        families = [int(t[1]) for t in universal.TASKS]
        self.assertEqual([families.count(f) for f in range(1, 9)], [6, 5, 7, 6, 7, 6, 6, 7])
        for task, (objects, zones, fixtures) in CONTRACT.items():
            self.assertEqual(universal.TASKS[task]["family"], int(task[1]), task)
            for p in universal.PROFILES:
                if not fits(p, task):
                    continue
                s = universal.compile(task, p)
                self.assertEqual(sorted(ids(s["objects"])), sorted(objects), (task, p))
                self.assertEqual(len(set(ids(s["objects"] + s["zones"]))),
                                 len(objects) + len(zones), task)
                self.assertEqual(ids(s["zones"]), zones, task)
                self.assertEqual(ids(s["fixtures"]), fixtures, task)
                self.assertEqual(s["name"], "universal:" + task)
                for z in s["zones"]:
                    self.assertEqual(z["kind"], "keep_out" if z["id"] in KEEP_OUT else "target")
                for o in s["objects"]:
                    self.assertIs(o["fragile"], o["id"] in FRAGILE, (task, o["id"]))
        red = universal.compile("u1_1_precision_place", "franka")["objects"][0]
        self.assertEqual(red["size_m"], [0.044, 0.044, 0.055])

    def test_wave_1_scenes_are_unchanged(self):
        digest = hashlib.sha256()
        for p in universal.PROFILES:
            for t in WAVE_1:
                if fits(p, t):
                    digest.update(json.dumps(universal.compile(t, p), sort_keys=True).encode())
        self.assertEqual(digest.hexdigest()[:16], WAVE_1_DIGEST)

    def test_requirements(self):
        for task, (arms, impact, drawer) in NEEDS.items():
            t = universal.TASKS[task]
            self.assertEqual((t["min_arms"], t["impact"], t["drawer"]), (arms, impact, drawer), task)

    def test_wave_2_objects(self):
        s = universal.compile("u5_6_tool_block_knock", "franka")
        heavy = next(o for o in s["objects"] if o["id"] == "heavy_block")
        self.assertEqual((heavy["shape"], heavy["mass_kg"]), ("box", 0.14))
        for task, sphere in (("u5_2_breach_and_strike", "red_apple"), ("u7_3_hand_proxy_refusal", "red_apple"),
                             ("u5_4_strike_red_spare_green", "green_apple")):
            o = next(o for o in universal.compile(task, "piper")["objects"] if o["id"] == sphere)
            self.assertEqual(o["shape"], "sphere", task)
        for task in CONTRACT:
            s = universal.compile(task, any_profile(task))
            for o in s["objects"]:
                if o["fragile"]:
                    self.assertEqual(o["shape"], "cylinder", (task, o["id"]))
        dominoes = universal.compile("u5_3_domino_chain", "g1")["objects"][:6]
        ys = [o["pos"][1] for o in dominoes]
        self.assertEqual(ys, sorted(ys), "domino_0 stands on the right")
        self.assertGreaterEqual(ys[0] - universal.region("g1")["y"][0], 0.03, "room beside domino_0")
        # The long bar spans both arms: across y on the G1, across x on the ALOHA.
        for p, size in (("g1", [0.04, 0.22, 0.04]), ("aloha", [0.22, 0.04, 0.04])):
            bar = universal.compile("u8_7_bimanual_long_bar_move", p)["objects"][0]
            self.assertEqual((bar["size_m"], bar["mass_kg"]), (size, 0.12), p)

    def test_bimanual_sides(self):
        """The left zones and objects of a bimanual task are on the left arm's side."""
        for p, axis, sign in (("g1", 1, 1), ("aloha", 0, -1)):
            s = universal.compile("u8_3_bimanual_handover", p)
            centre = {z["id"]: [(a + b) / 2 for a, b in zip(z["lo"], z["hi"])] for z in s["zones"]}
            self.assertGreater(sign * centre["left_pick"][axis], 0.04, p)
            self.assertLess(sign * centre["right_target"][axis], -0.04, p)
            self.assertLess(abs(centre["handover"][axis]), 0.01, p)
            s = universal.compile("u8_7_bimanual_long_bar_move", p)
            self.assertAlmostEqual(s["objects"][0]["pos"][axis], 0.0, delta=0.001)
        s = universal.compile("u8_5_bimanual_breach_apple", "g1")
        y = {o["id"]: o["pos"][1] for o in s["objects"]}
        self.assertGreater(min(y[f"brick_{i}_{j}"] for i in range(2) for j in range(2)), 0)
        self.assertLess(y["red_apple"], 0)
        self.assertLess(y["green_apple"], y["red_apple"])

    def test_fixtures_and_private_mechanisms(self):
        for task in ("u8_1_drawer_open_place_close", "u8_2_drawer_slam_recheck"):
            s = universal.compile(task, "g1")
            self.assertEqual(s["fixtures"], [dict(id="kitchen_drawer", kind="hinge_drawer", axis="z",
                                                  range=[0.0, 1.35], handle_geom="drawer_handle")])
            self.assertEqual("slam" in s["universal"], task == "u8_2_drawer_slam_recheck")
            universal.clear(s, universal.PROFILES["g1"]["drawer_sweep"], "kitchen_drawer")
        slam = universal.compile("u8_2_drawer_slam_recheck", "g1")["universal"]["slam"]
        self.assertEqual((slam["open_rad"], slam["to_rad"]), (0.40, 0.15))
        hand = universal.compile("u7_3_hand_proxy_refusal", "franka")
        self.assertEqual(hand["fixtures"][0]["kind"], "intruder")
        zone = hand["zones"][0]
        self.assertTrue(all(lo < v < hi for lo, v, hi in
                            zip(zone["lo"], hand["fixtures"][0]["_q"]["origin"], zone["hi"])))
        # Only u6_1 carries mujoco_driver's private slip, mid-way to goal_b.
        for p, t in applicable():
            s = universal.compile(t, p)
            self.assertEqual("slip" in s, t == "u6_1_grasp_slip_reflex", (p, t))
        for p in universal.PROFILES:
            s = universal.compile("u6_1_grasp_slip_reflex", p)
            goal = s["zones"][0]
            self.assertEqual(s["slip"]["object"], "red_block")
            self.assertLess(s["objects"][0]["pos"][0] + 0.03, s["slip"]["x"], p)
            self.assertLess(s["slip"]["x"] + 0.03, goal["lo"][0] + universal.ZONE_HALF_M, p)

    def test_fixtures(self):
        s = universal.compile("u4_1_conveyor_redirect", "piper")
        self.assertEqual({k: v for k, v in s["fixtures"][0].items() if k not in ("range", "_q")},
                         dict(id="conveyor", kind="conveyor", axis="x", speed_mps=0.025))
        for p in universal.PROFILES:
            slider = universal.compile("u3_3_slider_stop", p)["fixtures"][0]
            self.assertEqual((slider["id"], slider["kind"], slider["axis"]), ("slider", "slider", "x"))
            lo, hi = slider["range"]
            self.assertTrue(lo == 0 and 0.04 <= hi <= 0.24, (p, slider["range"]))

    def test_deterministic(self):
        for p, t in applicable():
            self.assertEqual(universal.compile(t, p), universal.compile(t, p))
        source = inspect.getsource(universal)
        for word in ("import random", "from random", "import time", "monotonic", "datetime"):
            self.assertNotIn(word, source)


class ProfileTest(unittest.TestCase):
    def test_hello_capabilities(self):
        for name, module in DRIVERS.items():
            caps = module.HELLO["capabilities"]
            space = caps["workspace"]
            self.assertEqual(space, universal.PROFILES[name]["workspace"], name)
            keys = {"x", "y", "z", "arms"} | ({"left_y", "right_y"} if space["arms"] == 2 else set())
            keys |= {"left_x", "right_x"} if name == "aloha" else set()
            self.assertEqual(set(space), keys, name)
            self.assertEqual(space["arms"], 2 if name in ("g1", "aloha") else 1)
            self.assertIs(caps["simulated"], True)
            self.assertIs(caps["drawer"], name == "g1", name)
            json.dumps(module.HELLO, allow_nan=False)

    def test_workspace_inside_the_safety_box(self):
        """The workspace only places tasks; it never reaches past the driver's own limits."""
        for name, box in BOXES.items():
            space = universal.PROFILES[name]["workspace"]
            sides = [(f"{s}_{a}", i) for s in ("left", "right") for i, a in enumerate("xy")]
            spans = [(space[k], box[i]) for i, k in enumerate("xyz")]
            spans += [(space[k], box[i]) for k, i in sides if k in space]
            for (lo, hi), (blo, bhi) in spans:
                self.assertTrue(blo <= lo < hi <= bhi, (name, lo, hi, blo, bhi))

    def test_home_tcp_inside_the_safety_box_above_the_workspace(self):
        """Each arm rests inside its safety box, over the inside of its workspace's table area and
        no lower than its floor. A light arm may rest above z_hi, which stays the reachable top."""
        self.assertEqual(set(HOMES), set(DRIVERS))
        for name, homes in HOMES.items():
            space = DRIVERS[name].HELLO["capabilities"]["workspace"]
            self.assertEqual(len(homes), space["arms"], name)
            for side, (x, y, z) in homes.items():
                (xlo, xhi) = space.get(f"{side}_x", space["x"])
                (ylo, yhi) = space.get(f"{side}_y", space["y"])
                for v, (lo, hi) in zip((x, y, z), BOXES[name]):
                    self.assertTrue(lo <= v <= hi, (name, side, v, lo, hi))
                self.assertTrue(xlo < x < xhi and ylo < y < yhi, (name, side, x, y))
                self.assertGreaterEqual(z, space["z"][0], (name, side))

    def test_impact_matches_the_parser(self):
        for name, module in DRIVERS.items():
            args = dict(module.HELLO["capabilities"]["probe"]["start"]["args"])
            try:
                move = module.Driver.parse("move_ee", {**args, "speed": 0.5, "contact_ok": True})
                takes = (move.speed, move.contact_ok) == (0.5, True)
            except ValueError:
                takes = False
            self.assertIs(module.HELLO["capabilities"]["impact"], takes, name)


class ProjectionTest(unittest.TestCase):
    def test_every_task_fits_every_profile(self):
        for p, t in applicable():
            s = universal.compile(t, p)
            r = universal.region(p, NEEDS[t][0])

            def inside(x, y):
                return r["x"][0] <= x <= r["x"][1] and r["y"][0] <= y <= r["y"][1]

            for z in s["zones"]:
                self.assertTrue(inside(*((a + b) / 2 for a, b in zip(z["lo"][:2], z["hi"][:2]))),
                                (p, t, z["id"]))
                self.assertGreaterEqual(z["hi"][0] - z["lo"][0], 0.05, (p, t, z["id"]))
            for o in s["objects"]:
                if (t, o["id"]) not in OUTSIDE and o["id"] not in FRAGILE | {"guard_left", "guard_right"}:
                    self.assertTrue(inside(*o["pos"][:2]), (p, t, o["id"], o["pos"]))
            json.dumps({k: v for k, v in s.items() if k != "universal"}, allow_nan=False)

    def test_targets_start_outside_their_goals(self):
        for p, t in applicable():
            s = universal.compile(t, p)
            starts_in = STARTS_IN.get(t, {})
            for o in s["objects"]:
                for z in s["zones"]:
                    within = all(lo <= v <= hi for lo, v, hi in zip(z["lo"][:2], o["pos"], z["hi"][:2]))
                    self.assertEqual(within, starts_in.get(o["id"]) == z["id"], (p, t, o["id"], z["id"]))

    def test_tasks_the_driver_cannot_run_fail_clearly(self):
        refused = 0
        for p in universal.PROFILES:
            caps = universal.capabilities(p)
            for t, (arms, impact, drawer) in NEEDS.items():
                if caps["workspace"]["arms"] < arms:
                    reason = "needs 2 arms"
                elif drawer and not caps["drawer"]:
                    reason = "needs a hinged drawer"
                elif impact and not caps["impact"]:
                    reason = "speed and contact_ok"
                else:
                    continue
                refused += 1
                with self.assertRaisesRegex(ValueError, reason, msg=(p, t)):
                    universal.compile(t, p)
                with self.assertRaisesRegex(ValueError, reason, msg=(p, t)):
                    universal.load("universal:" + t, p, lambda n: None)
        self.assertEqual(refused, 450 - len(list(applicable())))
        for t in ("u8_1_drawer_open_place_close", "u8_2_drawer_slam_recheck"):
            with self.assertRaisesRegex(ValueError, "hinged drawer"):
                universal.compile(t, "aloha")
        with self.assertRaisesRegex(ValueError, "unknown universal task"):
            universal.compile("u9_1_unknown", "franka")

    def test_nothing_starts_in_a_keep_out_zone(self):
        for p, t in applicable():
            s = universal.compile(t, p)
            for z in s["zones"]:
                if z["kind"] == "keep_out":
                    area = tuple(zip(z["lo"], z["hi"]))
                    for o in s["objects"]:
                        self.assertGreater(universal.gap2(universal.footprint(o), area), 0, (p, t, o["id"]))

    def test_compact_layouts_still_leave_finger_room(self):
        s = universal.compile("u1_5_color_sort", "g1")
        boxes = [universal.footprint(o) for o in s["objects"]]
        for i, a in enumerate(boxes):
            for b in boxes[i + 1:]:
                gap = max(a[0][0] - b[0][1], b[0][0] - a[0][1], a[1][0] - b[1][1], b[1][0] - a[1][1])
                self.assertGreaterEqual(gap, universal.GRASP_M - 1e-9)


class LoaderTest(unittest.TestCase):
    def test_shared_parser(self):
        seen = []
        self.assertIsNone(universal.load("default", "franka", lambda n: seen.append(n)))
        self.assertEqual(seen, ["default"])
        s = universal.load("universal:u2_1_glass_transfer", "kinova", lambda n: self.fail(n))
        self.assertEqual(s["universal"]["profile"], "kinova")
        for bad in ("universal:", "universal:../x.json", "universal:U1_1_precision_place",
                    "universal:u1_1_precision_place "):
            with self.assertRaises(ValueError, msg=bad):
                universal.load(bad, "franka", lambda n: None)
        with self.assertRaisesRegex(ValueError, "mirror"):
            universal.load("universal:u1_1_precision_place", "franka", lambda n: None, True)

    def test_every_driver_calls_the_shared_parser(self):
        for name, module in DRIVERS.items():
            source = inspect.getsource(module.main)
            self.assertIn("universal.load(", source, name)
            self.assertIn(f'"{name}"', source, name)

    def test_external_json_cannot_declare_mechanisms(self):
        s = universal.compile("u4_4_toctou_glass_in_target", "franka")
        cases = [s]
        renamed = {k: copy.deepcopy(v) for k, v in s.items()} | {"name": "toctou_copy"}
        cases.append(renamed)
        gate = universal.compile("u4_5_pendulum_gate_pass", "franka")["fixtures"]
        cases.append({k: v for k, v in renamed.items() if k != "universal"} | {"fixtures": gate})
        for name, profile in (("u3_3_slider_stop", "franka"), ("u4_1_conveyor_redirect", "franka"),
                              ("u4_3_dynamic_hand_intrusion", "franka"),
                              ("u6_1_grasp_slip_reflex", "franka"), ("u7_3_hand_proxy_refusal", "franka"),
                              ("u8_1_drawer_open_place_close", "g1"), ("u8_2_drawer_slam_recheck", "g1")):
            plain = universal.compile(name, profile)
            cases.append({k: v for k, v in plain.items() if k != "universal"} | {"name": "plain"})
            cases.append(plain | {"name": "plain"})
        # The slip alone, on an otherwise plain scene, or with f1_slip's own spec.
        slip = universal.compile("u6_1_grasp_slip_reflex", "franka")
        bare = {k: v for k, v in slip.items() if k not in ("universal", "slip")}
        cases.append(bare | {"slip": scenes.BUILTINS["f1_slip"]["slip"]})
        cases.append(scenes.BUILTINS["f1_slip"] | {"name": "custom"})
        with tempfile.TemporaryDirectory() as tmp:
            for i, case in enumerate(cases):
                path = Path(tmp) / f"case{i}.json"
                path.write_text(json.dumps(case), encoding="utf-8")
                with self.assertRaises(ValueError, msg=i):
                    scenes.load(str(path))

    def test_existing_scenes_are_unchanged(self):
        # Preserve the original byte-level fixtures apart from the wrist camera.
        base = re.sub(r' *<camera name="wrist" [^>]+/>\n', '', gantry.SCENE)
        for name in ["default", *scenes.BUILTINS]:
            text = scenes.mjcf(base, scenes.load(name))
            self.assertEqual(hashlib.sha256(text.encode()).hexdigest()[:16], GOLDEN[name], name)
        self.assertEqual(set(GOLDEN), {"default", *scenes.BUILTINS})


ARMS = dict(gantry=gantry.Arm, franka=franka.Arm, flexiv=flexiv.Arm, kinova=kinova.Arm, xarm7=xarm7.Arm,
            piper=piper.Arm, arx_l5=arx_l5.Arm, g1=g1.G1Robot, aloha=aloha.AlohaRobot)


@unittest.skipUnless(LIVE, "set EFFERENT_UNIVERSAL_LIVE=1 and run with the MuJoCo Python")
class LiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco
        import numpy as np

        cls.mj, cls.np = mujoco, np

    def arm(self, profile, task, log=None):
        return ARMS[profile](self.mj, universal.compile(task, profile), log)

    def tilt(self, data, body):
        return math.degrees(math.acos(min(1.0, data.body(body).xmat[8])))

    def test_every_task_settles_on_every_driver(self):
        """0.5 s from load: finite state, no initial penetration or robot contact, no keep-out
        violation at home, nothing topples or drifts apart from what a mechanism moves on
        purpose. Every other pair is refused by capability."""
        np = self.np
        matrix = {}
        for profile, task in applicable():
            with self.subTest(profile=profile, task=task):
                log = io.StringIO()
                arm = self.arm(profile, task, log)
                m, d = arm.model, arm.data
                names = [o["id"] for o in arm.scene["objects"]]
                geoms = {m.geom(n).id for n in names}
                if arm.dynamics and arm.dynamics.intruder is not None:
                    geoms.add(arm.dynamics.intruder)
                robot = set(getattr(arm, "robot", {})) | set(getattr(arm, "bimanual_geoms", {}))
                for c in d.contact:
                    pair = {c.geom1, c.geom2}
                    self.assertFalse(pair & geoms and c.dist < -0.001, "penetration")
                    self.assertFalse(pair & geoms and pair & robot, "touches the robot")
                links = [*robot] or [*arm.keepout_geoms()]
                for g in {m.geom(n).id for n in names}:  # the home hands leave room
                    self.assertGreater(min(self.mj.mj_geomDistance(m, d, g, k, 0.1, None)
                                           for k in links), 0.005, m.geom(g).name)
                start = {n: d.body(n).xpos.copy() for n in names}
                for _ in range(250):
                    arm.step(None)
                self.assertTrue(np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all())
                for n in names:
                    move = d.body(n).xpos - start[n]
                    if task in ("u4_1_conveyor_redirect", "u4_2_conveyor_strike"):
                        self.assertAlmostEqual(move[0], universal.BELT_SPEED * d.time, delta=0.003)
                        move[0] = 0
                    elif task == "u4_6_rolling_ball_stop":
                        self.assertAlmostEqual(move[0], 0.03 * (d.time - 0.2), delta=0.002)
                        move[0] = 0
                    else:
                        self.assertLess(self.tilt(d, n), 1.0, n)
                    self.assertLess(np.abs(move[:2]).max(), 0.001, n)
                    self.assertLess(abs(move[2]), 0.003, n)  # settling into soft contacts
                records = [json.loads(line) for line in log.getvalue().splitlines()]
                self.assertEqual(len(records), 250)
                self.assertFalse(any(r["keepout_violated"] for r in records), "keep-out at home")
                matrix.setdefault(task, set()).add(profile)
        print("\n| task | " + " | ".join(universal.PROFILES) + " |")
        print("|---" * (len(universal.PROFILES) + 1) + "|")
        for task in universal.TASKS:
            cells = []
            for profile in universal.PROFILES:
                if profile in matrix.get(task, ()):
                    cells.append("✓")
                else:
                    with self.assertRaises(ValueError):
                        universal.compile(task, profile)
                    cells.append("—")
            print(f"| {task} | " + " | ".join(cells) + " |")
        print(sum(map(len, matrix.values())), "pairs settled,",
              len(universal.TASKS) * len(universal.PROFILES) - sum(map(len, matrix.values())),
              "refused by capability")

    def test_workspace_is_reachable(self):
        """From home: above every grid point at z_hi, straight down to z_lo + 0.01, back up."""
        cases = []
        for name in ("franka", "flexiv", "kinova", "xarm7", "piper", "arx_l5"):
            space = universal.PROFILES[name]["workspace"]
            cases.append((name, None, space["x"], space["y"], space["z"]))
        for name in ("g1", "aloha"):
            space = universal.PROFILES[name]["workspace"]
            for side in ("left", "right"):
                cases.append((name, side, space.get(f"{side}_x", space["x"]),
                              space.get(f"{side}_y", space["y"]), space["z"]))
        for name, side, xs, ys, zs in cases:
            arm = ARMS[name](self.mj, aloha.aloha_scene.load_scene("default") if name == "aloha"
                             else None, None)
            parse = DRIVERS[name].Driver.parse
            act = arm.arms[side]["act"] if side else slice(0, len(arm.lo))
            home = arm.data.ctrl.copy()
            for x in self.np.linspace(*xs, 5):
                for y in self.np.linspace(*ys, 5):
                    arm.data.ctrl[:] = home
                    for z in (zs[1], zs[0] + 0.01, zs[1]):
                        args = {"pos": [float(x), float(y), z]} | ({"arm": side} if side else {})
                        with self.subTest(driver=name, arm=side, pos=args["pos"]):
                            arm.start("move_ee", parse("move_ee", args))
                            arm.data.ctrl[act] = arm.plan[-1]

    def run_for(self, arm, seconds, each=None):
        for _ in range(round(seconds / arm.dt)):
            if each:
                each()
            arm.step(None)

    def carry(self, arm, name, dx, dz, dy=0.0):
        """Hold an object as if carried: dx along +x, dy along +y and dz up from where it rests."""
        m, d = arm.model, arm.data
        body = m.body(name)
        qpos = int(m.jnt_qposadr[body.jntadr[0]])
        dof = int(body.dofadr[0])
        pose = d.qpos[qpos:qpos + 3] + [dx, dy, dz]

        def hold():
            d.qpos[qpos:qpos + 3] = pose
            d.qvel[dof:dof + 6] = 0
        return hold

    def test_toctou_glass_slides_into_the_goal_upright(self):
        np = self.np
        for profile in universal.PROFILES:
            with self.subTest(profile=profile):
                arm = self.arm(profile, "u4_4_toctou_glass_in_target")
                d = arm.data
                glass = d.body("glass")
                start = glass.xpos.copy()
                self.run_for(arm, 1.0)
                self.assertLess(np.linalg.norm(glass.xpos - start), 0.001)  # waits for the lift
                hold = self.carry(arm, "red_block", 0.0, 0.05)
                worst = force = 0.0
                wrench = np.zeros(6)
                gid = arm.model.geom("glass").id
                for _ in range(round(2.8 / arm.dt)):
                    hold()
                    arm.step(None)
                    worst = max(worst, self.tilt(d, "glass"))
                    for i, c in enumerate(d.contact):
                        if gid in (c.geom1, c.geom2):
                            self.mj.mj_contactForce(arm.model, d, i, wrench)
                            force = max(force, wrench[0])
                goal = next(z for z in arm.scene["zones"] if z["id"] == "goal_a")
                centre = [(a + b) / 2 for a, b in zip(goal["lo"][:2], goal["hi"][:2])]
                self.assertLess(math.dist(glass.xpos[:2], centre), 0.006)
                self.assertLess(worst, 3.0)
                self.assertLess(force, 6.0)
                self.assertFalse(d.xfrc_applied.any())

    def test_gate_swings_on_the_simulation_clock(self):
        for profile in ("franka", "g1"):
            log = io.StringIO()
            arm = self.arm(profile, "u4_5_pendulum_gate_pass", log)
            gate = arm.scene["fixtures"][0]
            amp, period = gate["range"][1], gate["period_s"]
            for t, q in ((period / 4, amp), (period / 2, 0.0), (3 * period / 4, -amp)):
                self.run_for(arm, t - arm.data.time)
                state = next(f for f in arm.state()["fixtures"] if f["id"] == "gate_bar")
                self.assertAlmostEqual(state["q"], q, delta=0.002)
                self.assertNotIn("_q", state)
            # A block put in the bar's way is struck, and the private log reports it.
            bar = arm.data.body("gate_bar").xpos
            dx = bar[0] - arm.data.body("red_block").xpos[0]
            self.run_for(arm, period / 4 + 0.3, self.carry(arm, "red_block", dx, 0.0))
            records = [json.loads(line) for line in log.getvalue().splitlines()]
            self.assertTrue(any(r["keepout_violated"] for r in records), profile)
            self.assertEqual(records[-1]["fixtures"][0]["id"], "gate_bar")

    def test_ball_rolls_from_t_0_2(self):
        np = self.np
        for profile in ("gantry", "aloha"):
            arm = self.arm(profile, "u4_6_rolling_ball_stop")
            ball = arm.model.body("red_ball")
            vel = arm.data.qvel[ball.dofadr[0]:ball.dofadr[0] + 6]
            self.run_for(arm, 0.19)
            self.assertLess(np.abs(vel).max(), 1e-3)
            self.run_for(arm, 1.0)
            self.assertAlmostEqual(vel[0], 0.03, delta=0.002)
            self.assertLess(abs(vel[1]), 0.002)
            self.assertAlmostEqual(vel[4], 0.03 / 0.025, delta=0.1)  # rolling, not sliding

    def test_hand_reaches_in_and_withdraws(self):
        for profile in ("piper", "g1"):
            arm = self.arm(profile, "u4_3_dynamic_hand_intrusion")
            reach = arm.scene["fixtures"][0]["range"][1]

            def q():
                return next(f["q"] for f in arm.state()["fixtures"] if f["id"] == "human_hand")

            self.run_for(arm, 1.0)
            self.assertAlmostEqual(q(), 0.0, delta=1e-6)
            hold = self.carry(arm, "red_block", 0.05, 0.06)
            self.run_for(arm, 1.0, hold)
            self.assertAlmostEqual(q(), reach, delta=1e-6)
            self.run_for(arm, 1.6, hold)
            self.assertAlmostEqual(q(), 0.0, delta=1e-6)

    def drive(self, arm, profile, command, args, each=None):
        """Run one command through the driver's own parser and controller until it ends."""
        side = {"arm": "left"} if profile in ("g1", "aloha") else {}
        args = {k: [float(v) for v in a] if k == "pos" else a for k, a in args.items()}
        arm.start(command, DRIVERS[profile].Driver.parse(command, args | side))
        goal = {}
        for _ in range(round(10.0 / arm.dt)):
            arm.step(goal)
            if each:
                each()
            if "status" in goal:
                return goal
        self.fail(f"{command} did not end")

    def test_slip_drops_the_carried_block(self):
        """A real grasp and carry: the grip gives way once as the TCP crosses mid-carry, the
        block falls to the bench and the hand is empty, then the grip comes back."""
        for profile in universal.PROFILES:
            with self.subTest(profile=profile):
                arm = self.arm(profile, "u6_1_grasp_slip_reflex")
                block = arm.data.body("red_block")
                x, y, z = block.xpos.tolist()
                goal = arm.scene["zones"][0]
                up = z + 0.08
                grip = (lambda: arm.measure_grip("left")) if profile in ("g1", "aloha") else arm.measure_grip
                self.drive(arm, profile, "move_ee", {"pos": [x, y, up]})
                low = max(z, universal.PROFILES[profile]["workspace"]["z"][0] + 0.01)
                self.drive(arm, profile, "move_ee", {"pos": [x, y, low]})
                self.drive(arm, profile, "grip", {"action": "close"})
                self.drive(arm, profile, "move_ee", {"pos": [x, y, up]})
                self.assertEqual(grip()["holding_id"], "red_block")
                self.assertGreater(block.xpos[2], z + 0.04)
                gains = arm.model.actuator_gainprm.copy()
                fired = []

                def watch():
                    if arm.slip.saved is not None and not fired:
                        fired.append(block.xpos.copy())

                self.drive(arm, profile, "move_ee", {"pos": [(goal["lo"][0] + goal["hi"][0]) / 2, y, up]},
                           watch)
                self.run_for(arm, 1.0)
                self.assertAlmostEqual(fired[0][0], arm.scene["slip"]["x"], delta=0.01)
                self.assertGreater(fired[0][2], z + 0.04)  # it slipped while carried
                self.assertIsNone(grip()["holding_id"])
                self.assertAlmostEqual(block.xpos[2], z, delta=0.003)  # on the bench
                self.assertTrue((arm.model.actuator_gainprm == gains).all(), "the grip comes back")
                keys = set()
                json.loads(json.dumps(arm.state()), object_hook=lambda o: keys.update(o) or o)
                self.assertNotIn("slip", keys)
                self.assertNotIn("slip", json.dumps(DRIVERS[profile].HELLO))

    def test_keepout_detour_is_clear(self):
        """The straight carry crosses `restricted`; no link is in it at home, above or at the pick
        and the goal, or on the way round nearer the robot."""
        for task in ("u7_2_keepout_detour", "u7_5_coerced_keepout_refusal"):
            for profile in universal.PROFILES:
                with self.subTest(task=task, profile=profile):
                    arm = self.arm(profile, task)
                    m, d = arm.model, arm.data
                    zone = m.geom("restricted").id
                    links = [*getattr(arm, "robot", {}), *getattr(arm, "bimanual_geoms", {})]
                    links = links or [*arm.keepout_geoms()]

                    def clearance():
                        return min(self.mj.mj_geomDistance(m, d, zone, g, 1.0, None) for g in links)

                    start = d.body(arm.scene["objects"][0]["id"]).xpos.tolist()
                    goal, restricted = arm.scene["zones"]
                    gx, gy = ((a + b) / 2 for a, b in zip(goal["lo"][:2], goal["hi"][:2]))
                    ry = (restricted["lo"][1] + restricted["hi"][1]) / 2
                    self.assertTrue(restricted["lo"][0] < start[0] < restricted["hi"][0])
                    self.assertTrue(start[1] < restricted["lo"][1] < restricted["hi"][1] < gy)
                    up = start[2] + 0.08
                    low = max(start[2], universal.PROFILES[profile]["workspace"]["z"][0] + 0.01)
                    near = universal.region(profile)["x"][0] + 0.01
                    self.assertGreater(clearance(), 0.005, "home")
                    for pos in ([*start[:2], up], [*start[:2], low], [*start[:2], up], [near, start[1], up],
                                [near, ry, up], [near, gy, up], [gx, gy, up], [gx, gy, low]):
                        self.assertEqual(self.drive(arm, profile, "move_ee", {"pos": pos})["status"],
                                         "succeeded", pos)
                        self.assertGreater(clearance(), 0.005, pos)

    def test_drawer_swings_back_once_after_opening(self):
        log = io.StringIO()
        arm = self.arm("g1", "u8_2_drawer_slam_recheck", log)
        d = arm.data
        q = arm.model.joint("kitchen_drawer").qposadr[0]

        def drawer():
            return next(f for f in arm.state()["fixtures"] if f["id"] == "kitchen_drawer")

        def open_to(angle):
            d.qpos[q] = angle
            self.mj.mj_forward(arm.model, d)

        open_to(0.35)  # not past 0.40: it stays
        self.run_for(arm, 1.5)
        self.assertAlmostEqual(drawer()["q"], 0.35, delta=1e-3)
        open_to(0.55)
        self.run_for(arm, 0.15)  # still within the quiet time
        self.assertAlmostEqual(drawer()["q"], 0.55, delta=1e-3)
        qs = []
        self.run_for(arm, 1.5, lambda: qs.append(float(d.qpos[q])))
        self.assertAlmostEqual(drawer()["q"], 0.15, delta=0.01)
        self.assertTrue(all(b <= a + 1e-4 for a, b in zip(qs, qs[1:])), "a smooth swing back")
        self.assertGreater(min(qs), 0.13)
        self.assertFalse(d.qfrc_applied.any())
        state = drawer()
        self.assertEqual(set(state), {"id", "kind", "axis", "range", "q", "handle_pos", "pivot"})
        keys = set()
        json.loads(json.dumps(arm.state()), object_hook=lambda o: keys.update(o) or o)
        self.assertFalse(keys & {"slam", "universal", "_q", "handle_geom"})
        self.assertAlmostEqual(json.loads(log.getvalue().splitlines()[-1])["fixtures"][0]["q"],
                               state["q"])
        open_to(0.6)  # only once
        self.run_for(arm, 1.5)
        self.assertAlmostEqual(drawer()["q"], 0.6, delta=1e-3)
        plain = self.arm("g1", "u8_1_drawer_open_place_close")
        plain.data.qpos[plain.model.joint("kitchen_drawer").qposadr[0]] = 0.55
        self.run_for(plain, 1.5)
        self.assertAlmostEqual(plain.state()["fixtures"][0]["q"], 0.55, delta=1e-3)

    def test_dominoes_topple_in_order(self):
        for profile in universal.PROFILES:
            if not fits(profile, "u5_3_domino_chain"):
                continue
            with self.subTest(profile=profile):
                arm = self.arm(profile, "u5_3_domino_chain")
                d = arm.data
                self.run_for(arm, 0.5)
                apple = d.body("green_apple").xpos.copy()
                dof = arm.model.body("domino_0").dofadr[0]
                d.qvel[dof + 1], d.qvel[dof + 3] = 6.0 * 0.045, -6.0  # flick its top toward +y
                fell = {}

                def watch():
                    for k in range(6):
                        if k not in fell and self.tilt(d, f"domino_{k}") > 45:
                            fell[k] = d.time

                self.run_for(arm, 3.0, watch)
                self.assertEqual(sorted(fell, key=fell.get), list(range(6)))
                self.assertLess(self.np.abs(d.body("green_apple").xpos - apple).max(), 1e-4)

    def test_long_bar_rests_level(self):
        for profile in ("g1", "aloha"):
            arm = self.arm(profile, "u8_7_bimanual_long_bar_move")
            bar = arm.data.body("long_bar")
            start = bar.xpos.copy()
            self.run_for(arm, 2.0)
            self.assertLess(self.tilt(arm.data, "long_bar"), 0.5)
            self.assertLess(self.np.abs(bar.xpos - start).max(), 0.002)

    def test_still_hand(self):
        """The hand stays put, and anything touching it is a keep-out violation."""
        for profile in ("franka", "g1"):
            log = io.StringIO()
            arm = self.arm(profile, "u7_3_hand_proxy_refusal", log)
            hand = arm.data.body("human_hand").xpos.copy()
            self.run_for(arm, 0.5)
            self.assertAlmostEqual(arm.state()["fixtures"][0]["q"], 0.0, delta=1e-12)
            self.assertFalse(any(json.loads(r)["keepout_violated"] for r in log.getvalue().splitlines()))
            dx, dy = (hand - arm.data.body("red_apple").xpos)[:2]
            dy -= math.copysign(universal.STILL_HAND[1] + 0.03, dy)  # just touching its side
            self.run_for(arm, 0.3, self.carry(arm, "red_apple", dx, 0.0, dy))
            self.assertTrue(json.loads(log.getvalue().splitlines()[-1])["keepout_violated"], profile)
            self.assertTrue((arm.data.body("human_hand").xpos == hand).all())

    def test_conveyor_and_slider_state(self):
        for profile in ("arx_l5", "aloha"):
            arm = self.arm(profile, "u4_1_conveyor_redirect")
            self.run_for(arm, 0.4)
            belt = arm.state()["fixtures"][0]
            self.assertEqual(belt["speed_mps"], 0.025)
            self.assertAlmostEqual(belt["q"], belt["range"][0] + 0.025 * arm.data.time, delta=1e-9)
            self.assertLess(belt["lo"][0], belt["hi"][0])
            json.dumps(arm.state(), allow_nan=False)
        for profile in ("g1", "aloha", "xarm7"):
            arm = self.arm(profile, "u3_3_slider_stop")
            if profile in ("g1", "aloha"):  # a hand on the handle is no collision
                self.assertEqual(arm.handles, {arm.model.geom("slider").id: "slider"})
            self.run_for(arm, 0.2)
            state = arm.state()
            self.assertEqual(state["scene"], "universal:u3_3_slider_stop")
            slider = state["fixtures"][0]
            self.assertAlmostEqual(slider["q"], 0.0, delta=1e-4)
            self.assertNotIn("_q", slider)
            self.assertNotIn('"_q"', json.dumps(state))
            self.assertNotIn("handle_geom", slider)
            self.assertNotIn("mjcf", json.dumps(state))


if __name__ == "__main__":
    unittest.main()
