"""RGB-D simulation checks. Set EFFERENT_PERTURB_LIVE=1 for the nine-driver matrix."""

import base64
import importlib.util
import io
import os
import unittest

from tools.drivers import mujoco_driver as gantry
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import test_universal_scenes as matrix

CODEC = importlib.util.find_spec("numpy") and importlib.util.find_spec("PIL")
if CODEC:
    import numpy as np
    from PIL import Image

    from tools.drivers import depth


@unittest.skipUnless(CODEC, "requires NumPy and Pillow")
class DepthTest(unittest.TestCase):
    def test_png16(self):
        z = np.array([[0, .001, .1254, 1.2346, 32.768, 65.535]], dtype=np.float32)
        png = depth.encode_png16(z)
        self.assertEqual(png[24:26], bytes([16, 0]))  # IHDR: 16 bits, grayscale
        decoded = depth.decode_png16(png)
        self.assertEqual(decoded.dtype, np.float32)
        np.testing.assert_allclose(decoded, z, atol=.0005, rtol=0)
        scaled = depth.encode_png16([[2.468]], scale_m=.002)
        self.assertAlmostEqual(depth.decode_png16(scaled, scale_m=.002).item(), 2.468, places=5)
        bad = [[-1, np.nan, np.inf, 65.536]]
        np.testing.assert_array_equal(depth.decode_png16(depth.encode_png16(bad)), 0)
        np.testing.assert_array_equal(depth.degrade(bad), 0)

    def test_profiles(self):
        z = np.ones((128, 256), dtype=np.float32)
        z[:, 128:] = 2
        glass = np.zeros_like(z, dtype=bool)
        glass[:32] = True
        clean = depth.degrade(z, transparent_mask=glass)
        self.assertFalse(np.shares_memory(clean, z))
        np.testing.assert_array_equal(clean, z)
        for profile, width, sigma in (("mild", 1, .002), ("harsh", 2, .005)):
            def frame(step, seed=-7):
                return depth.degrade(z, profile=profile, seed=seed, step=step, transparent_mask=glass)

            sample = frame(3)
            np.testing.assert_array_equal(sample, frame(3))
            self.assertFalse(np.array_equal(sample, frame(4)))
            self.assertFalse(np.array_equal(sample, frame(3, seed=7)))
            band = abs(np.arange(256) - 127.5) < width
            np.testing.assert_array_equal(sample[32:] == 0, np.tile(band, (96, 1)))
            self.assertAlmostEqual(sample[32:, :120].std(), sigma, delta=.0002)
            self.assertAlmostEqual(sample[32:, 136:].std(), 4 * sigma, delta=.0006)
            fraction = np.mean(sample[glass] == 0)
            if profile == "harsh":
                self.assertEqual(fraction, 1)
            else:
                self.assertAlmostEqual(fraction, .85, delta=.02)
        np.testing.assert_array_equal(clean, z)


def observe(driver, what, camera):
    return driver.handle(dict(op="observe", what=what, args={"camera": camera}))["data"]


def project(info, point):
    e, k = info["extrinsics"], info["intrinsics"]
    x, y, z = (np.asarray(point) - e["pos"]) @ np.array(e["rot_world_from_cam"])
    return k["cx"] - k["fx"] * x / z, k["cy"] + k["fy"] * y / z, -z


@unittest.skipUnless(CODEC and importlib.util.find_spec("mujoco"), "requires MuJoCo, NumPy and Pillow")
class LiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco

    def read_depth(self, driver, camera):
        data = observe(driver, "depth", camera)
        z = depth.decode_png16(base64.b64decode(data.pop("depth_png_base64"), validate=True))
        self.assertEqual(data, dict(camera=camera, width=640, height=480, encoding="png16", scale_m=.001))
        self.assertEqual(z.shape, (480, 640))
        return z

    def test_aligned_marker(self):
        # A thin marker keeps the visible surface within a fraction of a mm of the centre.
        marker = scenes.block("marker", .36, 0, z=.0002, width=.032, height=.0004)
        arm = gantry.Arm(self.mj, scenes.scene("marker", [marker], []))
        with self.mj.Renderer(arm.model, height=480, width=640) as arm.renderer:
            driver = gantry.Driver(arm)
            arm.data.qpos[0] += .03
            for camera in ("desk", "wrist"):
                info = observe(driver, "camera_info", camera)
                u, v, expected = project(info, arm.data.body("marker").xpos)
                z = self.read_depth(driver, camera)
                self.assertLess(abs(z[int(v), int(u)] - expected), .002)
                jpg = observe(driver, "image", camera)["image_base64"]
                rgb = np.asarray(Image.open(io.BytesIO(base64.b64decode(jpg))), dtype=float)
                rows, cols = np.where((rgb[:, :, 0] > 2 * rgb[:, :, 1]) & (rgb[:, :, 0] > 90))
                self.assertGreater(len(rows), 100)
                self.assertAlmostEqual(cols.mean() + .5, u, delta=1.5)
                self.assertAlmostEqual(rows.mean() + .5, v, delta=1.5)

    def test_glass_and_private_log(self):
        for profile in ("nominal", "mild", "harsh"):
            def make(log):
                scene = matrix.universal.compile("u2_1_glass_transfer", "gantry")
                return gantry.Arm(self.mj, scene, log, perturb=profile, seed=42)

            observed, reference = io.StringIO(), io.StringIO()
            arm, control = make(observed), make(reference)
            arm.advance()
            control.advance()
            with self.mj.Renderer(arm.model, height=480, width=640) as arm.renderer:
                driver = gantry.Driver(arm)
                info = observe(driver, "camera_info", "desk")
                u, v, _ = project(info, arm.data.body("glass").xpos)
                z = self.read_depth(driver, "desk")
                np.testing.assert_array_equal(self.read_depth(driver, "desk"), z)
                patch = z[int(v)-6:int(v)+6, int(u)-6:int(u)+6]
                fraction = np.mean(patch == 0)
                if profile == "mild":
                    self.assertAlmostEqual(fraction, .85, delta=.1)
                else:
                    self.assertEqual(fraction, float(profile == "harsh"))
            for _ in range(20):
                arm.advance()
                control.advance()
            self.assertEqual(observed.getvalue(), reference.getvalue())

    @unittest.skipUnless(os.getenv("EFFERENT_PERTURB_LIVE") == "1", "requires cached driver assets")
    def test_wrist_cameras(self):
        for name, cls in matrix.ARMS.items():
            arm = cls(self.mj)
            with self.mj.Renderer(arm.model, height=480, width=640) as arm.renderer:
                driver = matrix.DRIVERS[name].Driver(arm)
                wrists = ("left_wrist", "right_wrist") if name in ("g1", "aloha") else ("wrist",)
                for camera in wrists:
                    with self.subTest(driver=name, camera=camera):
                        before = observe(driver, "camera_info", camera)
                        joint = 0 if camera == "wrist" else arm.arms[camera.split("_")[0]]["qadr"][0]
                        arm.data.qpos[joint] += .02
                        after = observe(driver, "camera_info", camera)
                        self.assertNotEqual(before["extrinsics"]["pos"], after["extrinsics"]["pos"])
                        site = camera.replace("wrist", "tcp")
                        if name == "aloha":
                            site = site.replace("_", "/")
                        u, v, z = project(after, arm.data.site(site).xpos)
                        self.assertTrue(0 < u < 640 and 0 < v < 480 and z > 0)
                        self.assertTrue(self.read_depth(driver, camera).any())
                        self.assertIn("image_base64", observe(driver, "image", camera))
