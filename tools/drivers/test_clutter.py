"""Tabletop distractors. Set EFFERENT_UNIVERSAL_LIVE=1 for the MuJoCo matrix."""

import argparse
import io
import json
import math
import sys
import unittest
from unittest.mock import patch

from tools.drivers import clutter
from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import test_universal_scenes as matrix
from tools.drivers import universal_scenes as universal


class LayoutTest(unittest.TestCase):
    def test_default_and_cli(self):
        for flags in ([], ["--clutter", "none"], ["--clutter", "dense", "--seed", "-5"]):
            with patch.object(sys, "argv", ["driver", *flags]):
                args = gantry.parse_args(argparse.ArgumentParser())
            scene = universal.load("default", "gantry", scenes.load, options=args)
            if "--seed" in flags:
                self.assertEqual(scene["_clutter"], {"tier": "dense", "seed": -5})
                self.assertEqual(scene["objects"][0]["id"], "box")
            else:
                self.assertIsNone(scene)
        for profile, driver in matrix.DRIVERS.items():
            self.assertNotIn("clutter", driver.HELLO["capabilities"])
            homes = tuple(tuple(v[:2]) for v in matrix.HOMES[profile].values())
            self.assertEqual(clutter.HOMES.get(profile, ((.36, 0),)), homes)

    def test_replay_and_validation(self):
        scene = scenes.load("e1_conveyor")
        self.assertIs(clutter.generate(scene, "gantry", "none", 5), scene)
        for tier in ("light", "dense"):
            def build(seed):
                return clutter.generate(scene, "gantry", tier, seed)

            a, b = build(7), build(7)
            self.assertEqual(json.dumps(a), json.dumps(b))
            self.assertEqual(scenes.mjcf(gantry.SCENE, a), scenes.mjcf(gantry.SCENE, b))
            self.assertNotEqual(a["objects"], build(8)["objects"])
            self.assertEqual(scene, scenes.load("e1_conveyor"))
            with self.assertRaises(ValueError):
                scenes.validate(a)
        bad = scenes.load("a1_redirect")
        bad["objects"][0]["_parts"] = []
        with self.assertRaises(ValueError):
            scenes.validate(bad)
        full = scenes.load("a1_redirect")
        full["zones"][0].update(lo=[-.03, -.33, 0], hi=[.75, .33, .2])
        with self.assertRaisesRegex(ValueError, "insufficient"):
            clutter.generate(full, "gantry", "light", 0)

    def test_dimensions_bound_every_part(self):
        for shape, (size, parts) in clutter.SHAPES.items():
            for i, length in enumerate(size):
                for sign in (-1, 1):
                    axis = [0, 0, 0]
                    axis[i] = sign
                    self.assertAlmostEqual(clutter.extent(parts, axis), length / 2000, msg=shape)

    def test_low_impact_paths(self):
        # The hand aligns behind the fruit and traverses the wall end to end.
        for task, lane in (
            ("u5_4_strike_red_spare_green", ((.256, .433), (-.1075, -.1075))),
            ("u5_2_breach_and_strike", ((.2125, .2125), (-.214, .214))),
        ):
            scene = universal.compile(task, "gantry")
            for tier in ("light", "dense"):
                generated = clutter.generate(scene, "gantry", tier, 0)
                for o in generated["objects"][len(scene["objects"]):]:
                    self.assertGreaterEqual(universal.gap2(universal.footprint(o), lane), .060)

    def test_layouts(self):
        for profile, task in matrix.applicable():
            scene = universal.compile(task, profile)
            bench = universal.PROFILES[profile].get("bench", universal.FRANKA_BENCH)
            for tier, count in (("light", 2), ("dense", 7)):
                with self.subTest(profile=profile, task=task, tier=tier):
                    generated = clutter.generate(scene, profile, tier, 7)
                    items = generated["objects"][len(scene["objects"]):]
                    self.assertEqual(len(items), count)
                    self.assertTrue(any(len(o["_parts"]) > 1 for o in items))
                    blocked = list(clutter.exclusions(scene, profile))
                    for o in items:
                        self.assertFalse(o["fragile"])
                        area = universal.footprint(o)
                        self.assertEqual(area[2][0], 0)
                        for (lo, hi), (a, b) in zip(area, bench):
                            self.assertTrue(a < lo < hi < b)
                        self.assertGreaterEqual(min(universal.gap2(area, b) for b in blocked), clutter.GAP)
                        blocked.append(area)


@unittest.skipUnless(matrix.LIVE, "requires MuJoCo and cached assets")
class LiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco

    def test_fixed_steps(self):
        def run(tier, perturb):
            log = io.StringIO()
            scene = clutter.generate(scenes.load("a1_redirect"), "gantry", tier, 12)
            arm = gantry.Arm(self.mj, scene, log, perturb=perturb, seed=12)
            for _ in range(100):
                arm.step(None)
            return arm.data.qpos.tobytes(), arm.data.qvel.tobytes(), log.getvalue().encode()

        for tier in ("light", "dense"):
            for perturb in ("nominal", "harsh"):
                self.assertEqual(run(tier, perturb), run(tier, perturb))

    def test_protocol(self):
        for profile, driver in matrix.DRIVERS.items():
            with self.subTest(profile=profile):
                scene = universal.compile("u1_1_precision_place", profile)
                log = io.StringIO()
                arm = matrix.ARMS[profile](self.mj, clutter.generate(scene, profile, "dense", -9),
                                           log, perturb="mild", seed=-9)
                caps = arm.hello(driver.HELLO)["capabilities"]
                self.assertEqual(caps["clutter"], dict(tier="dense", seed=-9))
                self.assertEqual(caps["perturb"], dict(profile="mild", seed=-9))
                names = [o["id"] for o in arm.state()["objects"]]
                self.assertEqual(len(names), 8)
                arm.step(None)
                arm.step(None)
                first, second = map(json.loads, log.getvalue().splitlines())
                self.assertEqual((first["clutter"], first["seed"], first["perturb"]), ("dense", -9, "mild"))
                self.assertNotIn("clutter", second)
                self.assertEqual([o["id"] for o in first["objects"]], names)
                for o in first["objects"][1:]:
                    self.assertAlmostEqual(o["bottom_z_m"], 0, delta=.002)

    def test_settle(self):
        for profile, task in matrix.applicable():
            for tier in ("light", "dense"):
                with self.subTest(profile=profile, task=task, tier=tier):
                    scene = universal.compile(task, profile)
                    self.check_settle(profile, clutter.generate(scene, profile, tier, 0))

    def check_settle(self, profile, scene):
        arm = matrix.ARMS[profile](self.mj, scene)
        m, d = arm.model, arm.data
        geoms = {g for g, name in arm.graspable.items() if name in arm.parts}
        self.assertEqual(len(geoms), sum(map(len, arm.parts.values())))
        for c in d.contact:
            if geoms.intersection(c.geom):
                self.assertGreaterEqual(c.dist, -1e-7)
                self.assertIn(m.geom("table").id, c.geom)
        for name in arm.parts:
            self.assertGreater(m.body(name).mass[0], 0)
        start = {n: d.body(n).xpos.copy() for n in arm.parts}
        for _ in range(round(.5 / arm.dt)):
            arm.step(None)
        for name, pos in start.items():
            body = d.body(name)
            self.assertLess(math.dist(pos[:2], body.xpos[:2]), .001, name)
            self.assertLess(abs(body.xpos[2] - pos[2]), .003, name)
            self.assertGreater(body.xmat[8], math.cos(math.radians(1)), name)
