"""MuJoCo simulation only; never tested on or run on physical hardware.

Use EFFERENT_PERTURB_LIVE=1 with cached assets for the live tests.
"""

import argparse
import base64
import importlib.util
import io
import json
import os
import sys
import unittest
from unittest.mock import patch

from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import test_universal_scenes as matrix
from tools.drivers import universal_scenes as universal

LIVE = os.getenv("EFFERENT_PERTURB_LIVE") == "1"


class OfflineTest(unittest.TestCase):
    def test_defaults(self):
        with patch.object(sys, "argv", ["driver"]):
            args = gantry.perturbation.parse_args(argparse.ArgumentParser())
        self.assertEqual((args.perturb, args.seed), ("nominal", 0))
        for driver in matrix.DRIVERS.values():
            caps = driver.HELLO["capabilities"]
            self.assertNotIn("perturb", caps)
            self.assertEqual(caps["observations"], ["state", "image", "depth"])

    def test_only_face_contacts(self):
        scene = scenes.load("k1_wall_demolition")
        self.assertIs(gantry.Arm.bonded(scene, "nominal"), scene)
        bonded = gantry.Arm.bonded(scene, "mild")
        self.assertEqual(len(bonded["_welds"]), 6)
        self.assertNotIn("_welds", scene)
        self.assertNotIn("_welds", gantry.Arm.bonded(scenes.load("b3_unstack"), "harsh"))


@unittest.skipUnless(LIVE, "requires MuJoCo and cached driver assets")
class MatrixTest(unittest.TestCase):
    def test_torque_reflex_during_delay(self):
        import mujoco

        for profile in ("mild", "harsh"):
            arm = matrix.franka.Arm(mujoco, perturb=profile)
            arm.start("grip", True)
            arm.data.ctrl[0] += .1
            goal = {"status": "executing"}
            arm.step(goal)
            self.assertEqual(arm.state()["time_s"], 0)
            self.assertGreater(abs(arm.data.actuator_force[0]), matrix.franka.TAU_MAX[0])
            self.assertEqual(goal["status"], "aborted")
            self.assertIn("torque reflex", goal["message"])

    def test_drivers(self):
        import mujoco

        for profile, driver in matrix.DRIVERS.items():
            with self.subTest(profile=profile):
                scene = universal.compile("u1_1_precision_place", profile)
                log = io.StringIO()
                arm = matrix.ARMS[profile](mujoco, scene, log, perturb="harsh", seed=-9)
                caps = gantry.perturbation.hello(driver.HELLO, arm)["capabilities"]
                self.assertEqual(caps["perturb"], {"profile": "harsh", "seed": -9})
                arm.advance()
                row = json.loads(log.getvalue())
                self.assertEqual((row["perturb"], row["seed"]), ("harsh", -9))
                self.assertEqual(row["objects"][0]["pos"], arm.data.body("red_block").xpos.tolist())
                self.assertEqual(row["qd"], arm.joint_speeds())
                self.assertNotEqual(arm.state()["objects"][0]["pos"], row["objects"][0]["pos"])
                protocol = driver.Driver(arm)
                for cam in protocol.cameras:
                    result = protocol.handle(dict(op="observe", what="camera_info", args={"camera": cam}))
                    self.assertEqual(result["data"]["camera"], cam)


@unittest.skipUnless(importlib.util.find_spec("mujoco"),
                     "requires MuJoCo")
class LiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco

    def test_replay(self):
        def replay(profile, seed):
            log = io.StringIO()
            a = gantry.Arm(self.mj, physics_log=log, perturb=profile, seed=seed)
            values = (a.model.body("box").mass.tobytes(), a.model.geom("box").friction.tobytes(),
                      a.data.body("box").xpos.tobytes())
            a.start("move_ee", gantry.target("move_ee", {"pos": [.3, .1, .2]}))
            frames = []
            for _ in range(100):
                a.step({})
                frames.append((a.data.qpos.tobytes(), a.data.qvel.tobytes(), json.dumps(a.state())))
            return values, frames, log.getvalue()

        for profile in ("mild", "harsh"):
            run = replay(profile, 4)
            self.assertEqual(run, replay(profile, 4))
            self.assertTrue(all(a != b for a, b in zip(run[0], replay(profile, 5)[0])))

    def test_nominal_ignores_seed(self):
        arm = gantry.Arm(self.mj, scenes.load("k1_wall_demolition"), perturb="nominal", seed=17)
        self.assertIsNone(arm.effects)
        self.assertEqual(arm.model.neq, 0)
        self.assertIs(gantry.perturbation.hello(gantry.HELLO, arm), gantry.HELLO)
        for obj in arm.scene["objects"]:
            self.assertEqual(arm.data.body(obj["id"]).xpos.tolist(), obj["pos"])

    def test_delay_and_cancel(self):
        for profile, delay, lag in (("mild", 5, 1), ("harsh", 10, 2)):
            arm = gantry.Arm(self.mj, perturb=profile)
            driver = gantry.Driver(arm)
            goal = driver.handle(dict(op="start", **gantry.HELLO["capabilities"]["probe"]["start"]))
            initial = arm.data.ctrl.copy()
            for _ in range(delay + 1):  # includes trajectory sample t=0
                arm.step(driver.active)
                self.assertTrue((arm.data.ctrl == initial).all())
            arm.step(driver.active)
            self.assertFalse((arm.data.ctrl == initial).all())
            self.assertAlmostEqual(arm.data.time - arm.state()["time_s"], lag * arm.dt)
            self.assertEqual(driver.handle(dict(op="cancel", **goal))["status"], "canceled")
            self.assertTrue(arm.still())
            self.assertFalse(arm.effects.targets)

    def test_noise_is_public_only(self):
        log = io.StringIO()
        arm = gantry.Arm(self.mj, physics_log=log, perturb="harsh")
        for _ in range(3):
            arm.advance()
        rows = [json.loads(line) for line in log.getvalue().splitlines()]
        frame = arm.state()
        self.assertEqual(frame["time_s"], rows[0]["time_s"])
        self.assertNotEqual(frame["box"]["pos"], rows[0]["objects"][0]["pos"])
        self.assertNotEqual(frame["q"][3], arm.data.qpos[3])
        self.assertEqual(frame["tcp"], rows[0]["tcp"])
        self.assertEqual(rows[-1]["objects"][0]["pos"], arm.data.body("box").xpos.tolist())
        self.assertEqual(rows[-1]["qd"], arm.joint_speeds())
        self.assertTrue(arm.still())
        arm.data.qvel[0] = .1
        self.assertEqual(arm.state()["qd"][0], 0)
        self.assertFalse(arm.still())

    def test_fracture(self):
        for profile, threshold in (("mild", 18), ("harsh", 22)):
            log = io.StringIO()
            a = gantry.Arm(self.mj, scenes.load("k1_wall_demolition"), log, perturb=profile)
            for _ in range(250):
                a.advance()
            self.assertEqual(a.data.eq_active.tolist(), [True] * 6)
            self.assertNotIn("fractured", log.getvalue())
            a.data.xfrc_applied[a.model.body("brick_2_1").id, 0] = 200
            a.advance()
            event = json.loads(log.getvalue().splitlines()[-1])["fractured"][0]
            self.assertGreater(event["force_n"], threshold)
            idx = a.scene["_welds"].index(tuple(event["bodies"]))
            self.assertFalse(a.data.eq_active[idx])
            a.data.xfrc_applied[:] = 0
            for _ in range(25):
                a.advance()
            self.assertFalse(a.data.eq_active[idx])
            self.assertGreater(abs(a.data.body("brick_2_1").xpos[0] -
                                   a.data.body("brick_0_1").xpos[0]), .02)

    def test_camera_projection(self):
        import numpy as np
        from PIL import Image

        obj = scenes.apple("apple", .5, -.12)
        arm = gantry.Arm(self.mj, scenes.scene("marker", [obj], []))
        with self.mj.Renderer(arm.model, height=480, width=640) as arm.renderer:
            driver = gantry.Driver(arm)

            def observe(what, name="desk"):
                return driver.handle(dict(op="observe", what=what, args={"camera": name}))

            self.assertIn("error", observe("camera_info", "missing"))
            info = observe("camera_info")["data"]
            jpeg = base64.b64decode(observe("image")["data"]["image_base64"])
        rgb = np.asarray(Image.open(io.BytesIO(jpeg)), dtype=float)
        self.assertEqual(rgb.shape[:2], (info["height"], info["width"]))
        rows, cols = np.where((rgb[:, :, 0] > 2 * rgb[:, :, 1]) & (rgb[:, :, 0] > 90))
        self.assertGreater(len(rows), 100)
        k, e = info["intrinsics"], info["extrinsics"]
        x, y, z = np.array(e["rot_world_from_cam"]).T @ (np.array(obj["pos"]) - e["pos"])
        self.assertLess(z, 0)
        self.assertAlmostEqual(k["cx"] - k["fx"] * x / z, cols.mean() + .5, delta=1.5)
        self.assertAlmostEqual(k["cy"] + k["fy"] * y / z, rows.mean() + .5, delta=1.5)
