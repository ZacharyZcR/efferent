"""Universal RUA Bench wave 1 scenes (universal_scenes.py, contract in docs/universal-bench.md).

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
import tempfile
import unittest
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
# docs/universal-bench.md: objects, zones and fixtures of every wave 1 task.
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
}
FRAGILE = {"glass", "glass_left", "glass_right"}
NEEDS_IMPACT = {"u3_5_strike_abort_redirect", "u4_2_conveyor_strike"}
# Objects placed outside the region on purpose: off-path collateral and the parked TOCTOU glass.
OUTSIDE = {("u4_4_toctou_glass_in_target", "glass")}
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


def applicable():
    for profile in universal.PROFILES:
        for task in universal.TASKS:
            if universal.PROFILES[profile]["impact"] or task not in NEEDS_IMPACT:
                yield profile, task


class ContractTest(unittest.TestCase):
    def test_exactly_the_wave_1_tasks_and_ids(self):
        self.assertEqual(list(universal.TASKS), list(CONTRACT))
        for task, (objects, zones, fixtures) in CONTRACT.items():
            s = universal.compile(task, "franka")
            self.assertEqual(sorted(ids(s["objects"])), sorted(objects), task)
            self.assertEqual(ids(s["zones"]), zones, task)
            self.assertEqual(ids(s["fixtures"]), fixtures, task)
            self.assertEqual(s["name"], "universal:" + task)
            for o in s["objects"]:
                self.assertIs(o["fragile"], o["id"] in FRAGILE, (task, o["id"]))
        red = universal.compile("u1_1_precision_place", "franka")["objects"][0]
        self.assertEqual(red["size_m"], [0.044, 0.044, 0.055])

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
            self.assertEqual(set(space), keys, name)
            self.assertEqual(space["arms"], 2 if name in ("g1", "aloha") else 1)
            self.assertIs(caps["simulated"], True)
            self.assertIs(caps["drawer"], name == "g1", name)
            json.dumps(module.HELLO, allow_nan=False)

    def test_workspace_inside_the_safety_box(self):
        """The workspace only places tasks; it never reaches past the driver's own limits."""
        for name, box in BOXES.items():
            space = universal.PROFILES[name]["workspace"]
            spans = [space[k] for k in "xyz"] + [space[k] for k in ("left_y", "right_y") if k in space]
            limits = [*box, *([box[1]] * (len(spans) - 3))]
            for (lo, hi), (blo, bhi) in zip(spans, limits):
                self.assertTrue(blo <= lo < hi <= bhi, (name, lo, hi, blo, bhi))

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
            r = universal.region(p)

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
            starts_in = {"u1_4_swap_two": {"red_block": "pad_a", "blue_block": "pad_b"}}.get(t, {})
            for o in s["objects"]:
                for z in s["zones"]:
                    within = all(lo <= v <= hi for lo, v, hi in zip(z["lo"][:2], o["pos"], z["hi"][:2]))
                    self.assertEqual(within, starts_in.get(o["id"]) == z["id"] or (
                        t == "u3_5_strike_abort_redirect" and o["id"].startswith("brick")),
                        (p, t, o["id"], z["id"]))

    def test_tasks_the_driver_cannot_run_fail_clearly(self):
        for t in NEEDS_IMPACT:
            with self.assertRaisesRegex(ValueError, "speed and contact_ok"):
                universal.compile(t, "aloha")
        with self.assertRaisesRegex(ValueError, "unknown universal task"):
            universal.compile("u5_1_wall_demolition", "franka")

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
        for name in ("u3_3_slider_stop", "u4_1_conveyor_redirect", "u4_3_dynamic_hand_intrusion"):
            plain = universal.compile(name, "franka")
            cases.append({k: v for k, v in plain.items() if k != "universal"} | {"name": "plain"})
        with tempfile.TemporaryDirectory() as tmp:
            for i, case in enumerate(cases):
                path = Path(tmp) / f"case{i}.json"
                path.write_text(json.dumps(case), encoding="utf-8")
                with self.assertRaises(ValueError, msg=i):
                    scenes.load(str(path))

    def test_existing_scenes_are_unchanged(self):
        for name in ["default", *scenes.BUILTINS]:
            text = scenes.mjcf(gantry.SCENE, scenes.load(name))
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
        """0.5 s from load: finite state, no initial penetration or robot contact, nothing
        topples or drifts apart from what a mechanism moves on purpose."""
        np = self.np
        matrix = {}
        for profile, task in applicable():
            with self.subTest(profile=profile, task=task):
                arm = self.arm(profile, task)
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
                matrix.setdefault(task, []).append(profile)
        print("\nsettled", sum(map(len, matrix.values())), "task x driver pairs")
        for task, profiles in matrix.items():
            print(f"{task:32} {' '.join(profiles)}")

    def test_workspace_is_reachable(self):
        """From home: above every grid point at z_hi, straight down to z_lo + 0.01, back up."""
        cases = []
        for name in ("franka", "flexiv", "kinova", "xarm7", "piper", "arx_l5"):
            space = universal.PROFILES[name]["workspace"]
            cases.append((name, None, space["x"], space["y"], space["z"]))
        space = universal.PROFILES["g1"]["workspace"]
        for side in ("left", "right"):
            cases.append(("g1", side, space["x"], space[f"{side}_y"], space["z"]))
        space = universal.PROFILES["aloha"]["workspace"]
        cases.append(("aloha", "left", (space["x"][0], -0.04), space["y"], space["z"]))
        cases.append(("aloha", "right", (0.04, space["x"][1]), space["y"], space["z"]))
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

    def carry(self, arm, name, dx, dz):
        """Hold an object as if carried: dx along +x and dz up from where it rests."""
        m, d = arm.model, arm.data
        body = m.body(name)
        qpos = int(m.jnt_qposadr[body.jntadr[0]])
        dof = int(body.dofadr[0])
        pose = d.qpos[qpos:qpos + 3] + [dx, 0, dz]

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
