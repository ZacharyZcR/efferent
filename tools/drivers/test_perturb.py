"""MuJoCo simulation only; never tested on or run on physical hardware.

Use EFFERENT_PERTURB_LIVE=1 with cached assets for the live tests.
"""

import argparse
import base64
import importlib.util
import io
import json
import math
import os
import sys
import unittest
from unittest.mock import patch

from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import perturb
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

    def test_sim2real_profile_and_transforms(self):
        with patch.object(sys, "argv", ["driver", "--perturb", "sim2real", "--seed", "7"]):
            args = perturb.parse_args(argparse.ArgumentParser())
        self.assertEqual((args.perturb, args.seed), ("sim2real", 7))

        mild = perturb.PROFILES["mild"]
        harsh = perturb.PROFILES["harsh"]
        s2r = perturb.PROFILES["sim2real"]
        self.assertFalse(mild.sensor_noise)
        self.assertTrue(harsh.sensor_noise)
        self.assertTrue(s2r.sensor_noise)
        for field in ("delay_s", "frames", "mass", "friction", "damping", "xy_m", "break_n", "arm_mass"):
            self.assertEqual(getattr(s2r, field), getattr(harsh, field))
        self.assertEqual(mild.arm_mass, perturb.ARM_MASS_MILD)
        self.assertEqual(harsh.arm_mass, perturb.ARM_MASS_HARSH)
        self.assertTrue(mild.has_arm_mass_mismatch and harsh.has_arm_mass_mismatch and s2r.has_arm_mass_mismatch)
        self.assertFalse(mild.has_odom_drift or mild.has_handeye_bias or mild.depth_holes)
        self.assertFalse(harsh.has_odom_drift or harsh.has_handeye_bias or harsh.depth_holes)
        self.assertTrue(s2r.has_odom_drift and s2r.has_handeye_bias and s2r.depth_holes)
        self.assertEqual(perturb.DEPTH_HOLE_KINDS, ("transparent", "specular"))

        arm_bodies = ("left_shoulder_pitch_link", "right_elbow_link")
        am_a = perturb.ArmMassMismatch(harsh, 11, arm_bodies)
        am_b = perturb.ArmMassMismatch(s2r, 11, arm_bodies)
        am_c = perturb.ArmMassMismatch(harsh, 12, arm_bodies)
        self.assertEqual(am_a.scales, am_b.scales)
        self.assertNotEqual(am_a.scales, am_c.scales)
        for v in am_a.scales.values():
            self.assertTrue(harsh.arm_mass[0] <= v <= harsh.arm_mass[1])

        init = (-0.1, -0.1, math.pi / 4)
        odom_a = perturb.OdometryDrift(s2r, 11, init)
        odom_b = perturb.OdometryDrift(s2r, 11, init)
        odom_c = perturb.OdometryDrift(s2r, 12, init)
        self.assertEqual(odom_a.est_pose, odom_b.est_pose)
        self.assertNotEqual(odom_a.est_pose, odom_c.est_pose)
        self.assertLessEqual(abs(odom_a.est_pose[0] - init[0]), s2r.odom_init_xy_m)
        self.assertLessEqual(abs(odom_a.est_pose[1] - init[1]), s2r.odom_init_xy_m)
        self.assertLessEqual(
            abs(math.remainder(odom_a.est_pose[2] - init[2], math.tau)), s2r.odom_init_yaw_rad
        )

        # Updating with unchanged true pose must not drift.
        before = odom_a.est_pose
        odom_a.update(init)
        self.assertEqual(odom_a.est_pose, before)

        # Moving accumulates deterministic drift while C * T_true == T_est and C^-1 * C == I.
        moved = (0.4, 0.2, math.pi / 4 + 0.5)
        odom_a.update(moved)
        self.assertNotEqual(odom_a.est_pose, before)
        mapped_base = odom_a.to_est_pos([moved[0], moved[1], 0.0])
        self.assertAlmostEqual(mapped_base[0], odom_a.est_pose[0], places=12)
        self.assertAlmostEqual(mapped_base[1], odom_a.est_pose[1], places=12)

        pt = [0.65, -0.22, 0.81]
        self.assertEqual(
            [round(v, 12) for v in odom_a.to_true_pos(odom_a.to_est_pos(pt))],
            [round(v, 12) for v in pt],
        )
        q_xyzw = [0.1, -0.2, 0.3, math.sqrt(1 - 0.14)]
        q_est = odom_a.to_est_quat_xyzw(q_xyzw)
        q_back_wxyz = odom_a.to_true_quat_wxyz([q_est[3], *q_est[:3]])
        for a, b in zip(q_back_wxyz, [q_xyzw[3], *q_xyzw[:3]]):
            self.assertAlmostEqual(a, b, places=12)

        cams = ("head", "left_wrist", "right_wrist")
        he_a = perturb.HandEyeBias(s2r, 11, cams)
        he_b = perturb.HandEyeBias(s2r, 11, cams)
        he_c = perturb.HandEyeBias(s2r, 12, cams)
        self.assertEqual(he_a.biases, he_b.biases)
        self.assertNotEqual(he_a.biases, he_c.biases)
        eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        for cam in cams:
            pos, rot = he_a.apply(cam, [0.0, 0.0, 0.0], eye)
            self.assertTrue(all(abs(v) <= s2r.handeye_pos_m + 1e-12 for v in pos))
            for i in range(3):
                for j in range(3):
                    dot = sum(rot[k][i] * rot[k][j] for k in range(3))
                    self.assertAlmostEqual(dot, 1.0 if i == j else 0.0, places=12)
            trace = rot[0][0] + rot[1][1] + rot[2][2]
            angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
            self.assertLessEqual(angle, math.sqrt(3.0) * s2r.handeye_rot_rad + 1e-9)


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
