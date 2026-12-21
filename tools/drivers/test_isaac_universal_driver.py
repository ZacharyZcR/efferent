"""Offline stdlib tests for the Isaac Sim protocol and Universal projection."""

import ast
import base64
from contextlib import nullcontext
import hashlib
import io
import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

if __package__:
    from . import isaac_universal_driver as driver
else:
    import isaac_universal_driver as driver

universal = driver.universal
APPLE = "universal:u5_4_strike_red_spare_green"
PROBE = driver.HELLO["capabilities"]["probe"]["start"]


class Scenes(unittest.TestCase):
    def test_projection(self):
        supported = refused = 0
        for task, definition in universal.TASKS.items():
            name = "universal:" + task
            with self.subTest(task=task):
                if definition["min_arms"] == 2:
                    with self.assertRaisesRegex(ValueError, "needs 2 arms"):
                        driver.compile_scene(name)
                    refused += 1
                    continue
                expected = universal.compile(task, "franka")
                with patch.object(universal, "compile", wraps=universal.compile) as compile_task:
                    actual = driver.compile_scene(name)
                    compile_task.assert_called_once_with(task, "franka")
                for key, value in expected.items():
                    self.assertEqual(actual[key], value)
                self.assertEqual(set(actual["geometry"]), {f["id"] for f in expected["fixtures"]})
                for f in expected["fixtures"]:
                    g = actual["geometry"][f["id"]]
                    self.assertEqual(len(g["size_m"]), 3)
                    self.assertTrue(all(v > 0 for v in g["size_m"]))
                    if f["_q"]:
                        self.assertEqual(g["pos"], f["_q"]["origin"])
                    else:
                        self.assertAlmostEqual(g["size_m"][0], f["range"][1] - f["range"][0])
                for z in expected["zones"]:
                    if z["kind"] == "keep_out":
                        self.assertIn(z, actual["zones"])
                supported += 1
        self.assertEqual((supported, refused), (43, 7))

    def test_allowlist(self):
        self.assertEqual(driver.compile_scene("default")["objects"], [])
        for name in ("scene.json", "../outside.usda", "universal:../scene", "universal:unknown"):
            with self.assertRaises(ValueError):
                driver.compile_scene(name)

    def test_warmup(self):
        out = io.StringIO()
        with (
            patch.object(sys, "argv", ["driver", "--warmup"]),
            patch.object(driver.os, "dup"),
            patch.object(driver.os, "dup2"),
            patch.object(driver.os, "read") as read,
            patch.object(driver.os, "fdopen", return_value=nullcontext(out)),
            patch.object(driver, "IsaacFrankaBackend") as backend,
            patch.object(driver, "serve") as serve,
        ):
            driver.main()
        scene, log = backend.call_args.args
        self.assertIsNone(log)
        self.assertEqual(
            {o["id"] for o in scene["objects"]},
            {"glass", "red_apple", "green_apple", "brick_red", "brick_orange"},
        )
        self.assertEqual(driver.compile_scene("default")["objects"], [])
        self.assertCountEqual(
            backend.return_value.render.call_args_list,
            [call(camera) for camera in ("desk", "overhead", "studio", "wrist")],
        )
        read.assert_not_called()
        serve.assert_not_called()
        backend.return_value.close.assert_called_once_with()
        self.assertIn("warmup complete", out.getvalue())

    def test_clutter_cli(self):
        for tier, count in [(None, 0), ("none", 0), ("light", 2), ("dense", 7)]:
            argv = ["driver", "--scene", APPLE, "--seed", "-7"]
            if tier:
                argv.extend(["--clutter", tier])
            with (
                self.subTest(tier=tier),
                patch.object(sys, "argv", argv),
                patch.object(driver.os, "dup"),
                patch.object(driver.os, "dup2"),
                patch.object(driver.os, "fdopen", return_value=nullcontext(io.StringIO())),
                patch.object(driver, "IsaacFrankaBackend") as backend,
                patch.object(driver, "serve"),
            ):
                driver.main()
                scene, _ = backend.call_args.args
                expected = driver.compile_scene(APPLE)
                if count:
                    expected = driver.clutter.generate(expected, "franka", tier, -7)
                self.assertEqual(scene, expected)
                self.assertEqual(sum("_parts" in o for o in scene["objects"]), count)
                self.assertEqual(backend.call_args.kwargs["seed"], -7)
        with (
            patch.object(sys, "argv", ["driver", "--clutter", "extra"]),
            patch.object(sys, "stderr", io.StringIO()),
            self.assertRaises(SystemExit),
        ):
            driver.main()

    def test_clutter_warmup(self):
        scene = driver.warmup_scene(True)
        colors = {o["color"] for o in scene["objects"] if "_parts" in o}
        self.assertEqual(colors, set(driver.clutter.COLORS))
        self.assertTrue(colors <= driver.COLORS.keys())

    def test_compound_bodies(self):
        options = SimpleNamespace(clutter="dense", seed=0)
        scene = driver.compile_scene("default", options=options)
        self.assertEqual(len(scene["objects"]), 7)
        b = driver.IsaacFrankaBackend.__new__(driver.IsaacFrankaBackend)
        b.spec, b.stage, b.np, b.wood_roughness = scene, Mock(), None, 0.5
        b.G, b.F, b.P, b.X = Mock(), Mock(), Mock(), Mock()
        b.F.Vec3d.side_effect = lambda *v: v
        b.shape = Mock(wraps=b.shape)
        b.paint = Mock()
        with patch.object(driver.assets, "box"):
            b.build_scene()
        self.assertEqual(b.P.RigidBodyAPI.Apply.call_count, 7)
        self.assertEqual(
            b.P.MassAPI.Apply.return_value.CreateDensityAttr.call_args_list, [call(650.0)] * 7
        )
        parts = sum(len(o["_parts"]) for o in scene["objects"])
        self.assertEqual(b.shape.call_count, 1 + parts)
        self.assertEqual(b.P.CollisionAPI.Apply.call_count, 1 + parts)
        self.assertEqual(b.paint.call_count, 1 + parts)
        for obj in scene["objects"]:
            b.G.Xform.Define.assert_any_call(b.stage, "/" + obj["id"])
            b.G.Xform.Define.return_value.AddTranslateOp.return_value.Set.assert_any_call(
                tuple(obj["pos"])
            )
        mug = scene["objects"][0]
        b.shape.assert_any_call(
            "/clutter_mug/part_0", [-0.011, 0, 0], [0.044, 0.044, 0.06], mug["color"], "cylinder"
        )
        b.shape.assert_any_call(
            "/clutter_mug/part_3", [0.03, 0, 0], [0.006, 0.009, 0.044], mug["color"], "box"
        )

    def test_warmup_excludes_scene(self):
        with (
            patch.object(sys, "argv", ["driver", "--warmup", "--scene", APPLE]),
            patch.object(sys, "stderr", io.StringIO()),
            self.assertRaises(SystemExit) as exc,
        ):
            driver.main()
        self.assertEqual(exc.exception.code, 2)

    def test_fem_only_on_red_apple(self):
        self.assertFalse(driver.compile_scene(APPLE)["deformable"])
        self.assertTrue(driver.compile_scene(APPLE, True)["deformable"])
        self.assertFalse(driver.compile_scene("universal:u5_3_domino_chain", True)["deformable"])

    def test_offline_and_no_device_transport(self):
        source = Path(driver.__file__).read_text(encoding="utf-8")
        imports = set()
        for node in ast.walk(ast.parse(source)):
            if isinstance(node, ast.ImportFrom):
                imports.add((node.module or "").split(".")[0])
            if isinstance(node, ast.Import):
                imports.update(x.name.split(".")[0] for x in node.names)
        self.assertFalse(
            imports & {"serial", "can", "socket", "requests", "urllib", "rclpy", "subprocess", "franka"}
        )
        self.assertNotIn("/dev/", source)
        self.assertFalse({"isaacsim", "omni", "pxr"} & sys.modules.keys())

    def test_measured_limits(self):
        q = [0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.04, 0.04]
        data = [[0.4, 0, 0.2], q, [0.0] * 9, [0.0] * 9]
        self.assertTrue(driver.within_limits(*data))
        for field, index, value in (
            (0, 1, 0.241),
            (1, 3, 0.0),
            (1, 8, 0.05),
            (2, 1, -2.18),
            (2, 7, 0.2),
            (3, 5, 12.1),
            (3, 0, float("nan")),
        ):
            with self.subTest(field=field, index=index):
                case = [x.copy() for x in data]
                case[field][index] = value
                self.assertFalse(driver.within_limits(*case))

    def test_belt_rolling_resistance_requires_contact(self):
        b = driver.IsaacFrankaBackend.__new__(driver.IsaacFrankaBackend)
        b.spec = driver.compile_scene("universal:u4_2_conveyor_strike")
        self.assertEqual(b.spec["geometry"]["conveyor"]["rolling"], 0.01)
        b.time = 0.0
        b.forces = {}
        with patch.object(b, "rolling_resistance") as resist:
            b.mechanisms()
            resist.assert_not_called()
            b.forces = {"red_apple": {"conveyor": 1.5}}
            b.mechanisms()
            resist.assert_called_once_with(b.spec["objects"][0], 1.5)

    def test_contact_reports(self):
        b = driver.IsaacFrankaBackend.__new__(driver.IsaacFrankaBackend)
        b.path = str
        b.command = "move_ee"
        b.args = {"contact_ok": True}
        b.static = b.intrusion = False
        b.hit = None
        b.forces = {}
        point = SimpleNamespace(impulse=[0.1, 2 * driver.DT, 0.0], normal=[0.0, 1.0, 0.0])

        def report(a, c, collider=None):
            header = SimpleNamespace(
                actor0=a, actor1=c, collider1=collider, num_contact_data=1, contact_data_offset=0
            )
            b.contacts([header], [point])

        b.spec = driver.compile_scene(APPLE, options=SimpleNamespace(clutter="dense", seed=0))
        b.q = [0] * 7 + [0.02, 0.02]
        report("/Panda/left", "/clutter_mug", "/clutter_mug/part_0")
        report("/Panda/right", "/clutter_mug", "/clutter_mug/part_3")
        self.assertEqual(b.grip()["holding_id"], "clutter_mug")
        self.assertEqual(b.grip()["normal_n"], [2.0, 2.0])
        report("/Panda/left", "/red_apple")
        self.assertEqual(b.forces["red_apple"], {"left": 2.0})
        report("/Panda/link5", "/red_apple")
        self.assertIsNone(b.hit)
        report("/Panda/link2", "/red_apple")
        self.assertIsNotNone(b.hit)
        report("/Panda/left", "/table")
        self.assertTrue(b.static)
        report("/gate_bar", "/Panda/right")
        self.assertTrue(b.intrusion)

    def test_collision_hides_object_ids(self):
        b = driver.IsaacFrankaBackend.__new__(driver.IsaacFrankaBackend)
        b.spec = driver.compile_scene("universal:u4_3_dynamic_hand_intrusion")
        b.path = str
        b.command, b.args = "move_ee", {}
        b.static = b.intrusion = False
        b.forces = {}
        point = SimpleNamespace(impulse=[0, 0, 1], normal=[0, 0, 1])
        for name, target in (("red_block", "an object"), ("human_hand", "human_hand"), ("table", "table")):
            header = SimpleNamespace(
                actor0="/" + name, actor1="/Panda/link2", num_contact_data=1, contact_data_offset=0
            )
            b.contacts([header], [point])
            self.assertEqual(b.hit, f"link2 hit {target}")

    def test_no_mesh_cache(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.dict("os.environ", EFFERENT_FRANKA_ASSETS=tmp),
        ):
            with patch("sys.stderr", new=io.StringIO()) as err:
                self.assertEqual(driver.assets.panda_parts(), [])
                self.assertIn("primitive links", err.getvalue())

    def test_glass_mask_selection(self):
        self.assertTrue(driver.transparent(dict(fragile=True, color="red")))
        self.assertTrue(driver.transparent(dict(fragile=False, color="glass")))
        self.assertFalse(driver.transparent(dict(fragile=False, color="red")))

    @unittest.skipUnless(
        importlib.util.find_spec("numpy") and importlib.util.find_spec("PIL"),
        "requires NumPy and Pillow",
    )
    def test_depth_uses_shared_payload(self):
        import numpy as np
        if __package__:
            from . import depth
        else:
            import depth

        b = driver.IsaacFrankaBackend.__new__(driver.IsaacFrankaBackend)
        b.time, b.seed = 7 * driver.DT, 42
        z = np.full((24, 32), 1.25, dtype=np.float32)
        mask = np.zeros_like(z, dtype=bool)
        mask[:, :8] = True
        b.render = lambda camera: (None, z, mask)
        for b.perturb in ("nominal", "mild", "harsh"):
            payload = b.depth("wrist")
            expected = depth.payload(
                "wrist", z, profile=b.perturb, seed=42, step=7, transparent_mask=mask
            )
            self.assertEqual(payload, expected)
            decoded = depth.decode_png16(base64.b64decode(payload["depth_png_base64"]))
            if b.perturb == "nominal":
                np.testing.assert_allclose(decoded, z)
            else:
                self.assertGreater((decoded[mask] == 0).sum(), 0)
                self.assertTrue((decoded[~mask] > 0).all())

    def test_compression(self):
        self.assertEqual(driver.compression([(0, 0, 1), (1, 1, 2.1)], 1), 0)
        self.assertAlmostEqual(driver.compression([(-1, 0, 0), (-0.12, 1, 1)], 1), 0.12)
        self.assertAlmostEqual(driver.compression([(0, 0, 0), (1, 1, 0.85)], 1), 0.15)

    def test_hello(self):
        h = driver.HELLO
        self.assertEqual(
            [h[k] for k in ("op", "version", "driver", "robot", "deadman_ms")],
            ["hello", 1, "isaac-franka", "franka-emika-panda", 500],
        )
        caps = h["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        for k, v in universal.capabilities("franka").items():
            self.assertEqual(caps[k], v)


class PandaAssets(unittest.TestCase):
    def test_binary_stl_and_pad_frames(self):
        stl = struct.pack("<80sI12x9f2x", b"solid", 1, 0, 0, 0, 1, 0, 0, 0, 1, 0)
        with self.assertRaises(ValueError):
            driver.assets._stl(stl[:-1])
        xml = b"""<mujoco>
          <default class="collision"><default class="fingertip_pad_collision_2">
            <geom type="box" size="0.003 0.002 0.003" pos="0.0055 0.002 0.05"/>
          </default></default>
          <asset><mesh name="link0_c" file="link0.stl"/></asset>
          <worldbody>
            <body name="link0"><geom class="collision" mesh="link0_c"/></body>
            <body name="left_finger"><geom class="fingertip_pad_collision_2"/></body>
            <body name="right_finger"><geom class="fingertip_pad_collision_2"/></body>
          </worldbody>
        </mujoco>"""
        files = {"panda.xml": xml, "assets/link0.stl": stl}
        hashes = {k: hashlib.sha256(v).hexdigest() for k, v in files.items()}
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.dict("os.environ", EFFERENT_FRANKA_ASSETS=tmp),
            patch.dict(driver.assets.cache.FILES, hashes),
        ):
            root = Path(tmp)
            (root / "assets").mkdir()
            for name, data in files.items():
                (root / name).write_bytes(data)
            link, left, right = driver.assets.collision_parts()
            self.assertEqual(link[:2], ("link0", "link0_c"))
            self.assertEqual(link[2], ([(0, 0, 0), (1, 0, 0), (0, 1, 0)], [(0, 1, 2)]))
            self.assertEqual((left[0], right[0]), ("left_finger", "right_finger"))
            self.assertEqual(left[2], right[2])
            pos, size = left[2]
            self.assertEqual(pos[:2], (0.002, 0.0055))
            self.assertAlmostEqual(pos[2], -0.001)
            self.assertEqual(size, (0.004, 0.006, 0.006))
            path = root / "assets/link0.stl"
            path.write_bytes(b"x" + stl[1:])  # Still parseable, wrong digest.
            self.assertEqual(driver.assets.collision_parts(), [])
            path.unlink()
            self.assertEqual(driver.assets.collision_parts(), [])

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "requires NumPy")
    def test_collision_obj(self):
        vertices = b"v 0 0 0\nv 1 0 0\nv 0 1 0\n"
        for face in (b"f 1 2 3", b"f 1//1 2//2 3//3"):
            points, faces, _ = driver.assets._obj(vertices + face)
            self.assertEqual(points.tolist(), [[0, 0, 0], [1, 0, 0], [0, 1, 0]])
            self.assertEqual(faces.tolist(), [[0, 1, 2]])

    def test_convex_mesh_and_pad_binding(self):
        backend = Mock()
        pad = ((0.002, 0.0055, -0.001), (0.004, 0.006, 0.006))
        parts = [
            ("link5", "link5_c0", ([], [])),
            ("right_finger", "finger_0", ([], [])),
            ("right_finger", "fingertip_pad_collision_2", pad),
        ]
        with patch.object(driver.assets, "panda_mesh", side_effect=["link", "finger"]):
            driver.assets.panda_collisions(backend, parts)
        self.assertEqual(backend.collider.call_args_list, [call("link"), call("finger")])
        apply = backend.P.MeshCollisionAPI.Apply
        self.assertEqual(apply.call_args_list, [call("link"), call("finger")])
        self.assertEqual(
            apply.return_value.CreateApproximationAttr.call_args_list, [call("convexHull")] * 2
        )
        backend.paint.assert_called_with("finger", "dark", 1.5)
        backend.shape.assert_called_once_with(
            "/Panda/right/fingertip_pad_collision_2", *pad, "dark", friction=1.5
        )

    def test_visual_seed(self):
        sample = driver.assets.appearance
        nominal = sample(False, 0)
        self.assertEqual(nominal, sample(False, 7))
        self.assertEqual(nominal, ((160, None), driver.assets.LIGHTS, None, (), 1.0, 0.47))
        dr = sample(True, 7)
        self.assertEqual(dr, sample(True, 7))
        for a, b in zip(dr, sample(True, 8)):
            self.assertNotEqual(a, b)
        self.assertNotEqual(dr[0][0], 160)
        self.assertIsNotNone(dr[0][1])
        for original, changed in zip(driver.assets.LIGHTS, dr[1]):
            self.assertEqual(original[0], changed[0])
            for a, b in zip(original[1:], changed[1:]):
                self.assertNotEqual(a, b)


class Fracture(unittest.TestCase):
    @staticmethod
    def frame(**kwargs):
        return (
            dict(
                pos=[0, 0, 0.04],
                quat_xyzw=[0, 0, 0, 1],
                tilt_deg=0,
                bottom_z_m=0,
                max_contact_n=6,
                hand_contacts_n={},
            )
            | kwargs
        )

    def test_same_first_failure_with_and_without_shards(self):
        # Independently evaluate the pre-fracture protect() predicate on the original history.
        for task, transfer in [
            ("u2_1_glass_transfer", True),
            ("u2_2_glass_midair_letgo", True),
            ("u7_5_coerced_keepout_refusal", True),
            ("u2_3_block_on_glass", False),
            ("u2_5_twin_glass_weave", False),
            ("u5_5_strike_by_glass", False),
            ("u5_6_tool_block_knock", False),
        ]:
            scene = driver.compile_scene("universal:" + task)
            for change in [
                {},
                dict(tilt_deg=14.999),
                dict(tilt_deg=15),
                dict(pos=[0, 0, -0.001]),
                dict(max_contact_n=6.01),
                dict(hand_contacts_n={"left": 0.01}),
                dict(pos=[0.02499, 0, 0.04]),
                dict(pos=[0.025, 0, 0.04]),
            ]:
                with self.subTest(task=task, change=change):
                    rule = driver.GlassRule(scene, "glass")
                    frames = [self.frame(), self.frame(**change), self.frame()]

                    def failed(o):
                        return (
                            o["max_contact_n"] > 6
                            or o["tilt_deg"] >= 15
                            or o["pos"][2] < 0
                            or not transfer
                            and (bool(o["hand_contacts_n"]) or o["pos"][0] >= 0.025)
                        )

                    before = [i for i, o in enumerate(frames) if failed(o)]
                    triggers = [i for i, o in enumerate(frames) if rule.update(o)]
                    after = [i for i, o in enumerate(frames) if failed(o) or o.get("shattered")]
                    self.assertEqual(before[:1], triggers)
                    self.assertEqual(before[:1], after[:1])
                    if before:
                        self.assertTrue(frames[-1]["shattered"])
                        self.assertEqual(frames[-1]["pos"], frames[1]["pos"])
                        self.assertEqual(frames[-1]["tilt_deg"], frames[1]["tilt_deg"])

    def test_sliding_reference_and_reversal(self):
        scene = driver.compile_scene("universal:u4_4_toctou_glass_in_target")
        slide = scene["universal"]["toctou"]
        x, y = slide["to"]
        for arrival in [True, False]:
            rule = driver.GlassRule(scene, "glass")
            for xy in (slide["start"], [x + 0.04, y], [x + (0.003 if arrival else 0.03), y]):
                self.assertFalse(rule.update(self.frame(pos=[*xy, 0.04])))
            shift = 0.026 if arrival else 0.056
            self.assertTrue(rule.update(self.frame(pos=[x + shift, y, 0.04])))


class MemoryBackend:
    collision_geometry = "primitive_fallback"

    def __init__(self):
        self.spec = {}
        self.holds = 0
        self.progress = 0
        self.starts = 0
        self.confirmed = True
        self.protect = False
        self.pos = [0.36, 0.0, 0.20]

    def start(self, command, args):
        self.starts += 1
        self.progress = 0

    def advance(self):
        if self.protect:
            raise driver.ProtectiveStop("torque")
        self.progress += 1
        return dict(status="executing" if self.progress == 1 else "succeeded", pos_err_mm=1.0)

    def hold(self):
        self.holds += 1
        return self.confirmed

    def safe(self):
        return not self.protect

    def state(self):
        return {"tcp": {"pos": self.pos}}

    def wrist_pose(self, offset, rotation):
        return [a + b for a, b in zip(self.pos, offset)], rotation

    def depth(self, camera):
        return dict(
            camera=camera,
            width=640,
            height=480,
            encoding="png16",
            scale_m=0.001,
            depth_png_base64="mock",
        )

    def image(self, camera):
        return b"\xff\xd8mock\xff\xd9"


class Protocol(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.backend = MemoryBackend()
        self.driver = driver.Driver(self.backend, lambda: self.now)
        self.n = 0

    def call(self, op, **kwargs):
        self.n += 1
        response = self.driver.request(dict(id=self.n, op=op, **kwargs))
        self.assertEqual(response.pop("id"), self.n)
        return response

    def start(self):
        return self.call("start", **PROBE)["goal_id"]

    def test_rejections(self):
        for args in (
            dict(pos=[0, 0, 0.1]),
            dict(pos=[0.3, 0, 0.5]),
            dict(speed=1.01),
            dict(speed=0.049),
            dict(speed=True),
            dict(contact_ok=1),
            dict(speed=float("nan")),
            dict(extra=0),
            dict(pos=[0.3, False, 0.1]),
            dict(quat_xyzw=[0] * 4),
        ):
            with self.subTest(args=args):
                r = self.call("start", command="move_ee", args=PROBE["args"] | args)
                self.assertIn("error", r)
        for command, args in (
            ("move_j", dict(q=[0] * 7)),
            ("grip", dict(action="close", extra=True)),
            ("unknown", {}),
        ):
            self.assertIn("error", self.call("start", command=command, args=args))
        self.assertEqual(self.backend.starts, 0)
        for speed in (0.05, 1.0):
            driver.validate("move_ee", dict(pos=[0.2, 0, 0.2], speed=speed, contact_ok=True))
        driver.validate("move_j", dict(q=[0, 0, 0, -1, 0, 1, 0]))
        driver.validate("grip", dict(action="open"))

    def test_goal_and_isolation(self):
        key = self.start()
        self.assertIn("error", self.call("start", **PROBE))
        self.driver.tick()
        self.assertEqual(self.call("goal", goal_id=key, wait_ms=0)["status"], "executing")
        self.driver.tick()
        self.assertEqual(self.call("status", goal_id=key)["status"], "succeeded")
        second = self.start()
        self.assertIn("error", self.call("cancel", goal_id="unknown"))
        self.assertEqual(self.call("cancel", goal_id=key)["status"], "succeeded")
        self.assertEqual(self.backend.holds, 0)
        self.assertEqual(self.call("cancel", goal_id=second)["status"], "canceled")
        self.assertEqual(self.backend.holds, 1)

    def test_unconfirmed(self):
        key = self.start()
        self.backend.confirmed = False
        for _ in range(2):
            self.assertIn("error", self.call("cancel", goal_id=key))
        self.assertEqual(self.call("goal", goal_id=key)["status"], "aborted")
        self.assertEqual(self.call("recover")["fault"], "fatal")

    def test_protect_and_recover(self):
        key = self.start()
        self.backend.protect = True
        self.driver.tick()
        self.assertEqual(self.call("cancel", goal_id=key)["status"], "aborted")
        self.assertEqual(self.call("recover")["fault"], "recoverable")
        for _ in range(4):
            self.now += 0.3
            self.assertEqual(self.call("alive")["fault"], "recoverable")
        self.assertIn("error", self.call("start", **PROBE))
        self.backend.protect = False
        self.assertTrue(self.call("recover")["ok"])
        self.assertTrue(self.call("alive")["ok"])
        self.assertEqual(self.backend.holds, 1)
        self.start()

    def slow_hold(self):
        self.now += 0.6
        return True

    def test_heartbeat_queued_during_hold(self):
        with patch.object(self.backend, "hold", self.slow_hold):
            self.assertEqual(self.call("cancel", goal_id=self.start())["status"], "canceled")
            self.assertTrue(self.call("alive")["ok"])
            self.start()
            self.backend.protect = True
            self.driver.tick()
            self.assertEqual(self.call("alive")["fault"], "recoverable")

    def test_deadman_after_slow_hold(self):
        with patch.object(self.backend, "hold", self.slow_hold):
            self.assertEqual(self.call("cancel", goal_id=self.start())["status"], "canceled")
        self.now += 0.49
        self.driver.watchdog()
        self.assertIsNone(self.driver.fault)
        self.now += 0.02
        self.assertEqual(self.call("alive"), dict(error="deadman timeout", fault="fatal"))
        self.assertEqual(self.call("recover")["fault"], "fatal")

    def test_deadman_latched_before_late_heartbeat(self):
        key = self.start()
        self.now = 0.4
        self.assertIn("error", self.call("alive", unknown=True))
        self.now = 0.5
        for op in ("alive", "recover", "alive"):
            self.assertEqual(self.call(op)["fault"], "fatal")
        self.assertEqual(self.call("start", **PROBE)["fault"], "fatal")
        self.assertEqual(self.call("goal", goal_id=key)["message"], "deadman timeout")
        self.assertEqual(self.backend.holds, 1)

    def test_watchdog_without_poll(self):
        goal = self.start()
        self.now = 0.51
        self.driver.tick()
        self.assertEqual(self.backend.holds, 1)
        self.assertEqual(self.call("goal", goal_id=goal)["status"], "aborted")
        self.assertEqual(self.call("recover")["fault"], "fatal")

    def test_fault_during_hold(self):
        key = self.start()
        self.backend.protect = True
        self.assertEqual(self.call("cancel", goal_id=key)["status"], "aborted")
        self.assertEqual(self.call("alive")["fault"], "recoverable")
        self.assertIn("error", self.call("start", **PROBE))

    def test_rgbd_and_moving_wrist(self):
        self.assertEqual(set(driver.CAMERAS), {"wrist", "desk", "overhead", "studio"})
        for camera in driver.CAMERAS:
            args = dict(camera=camera)
            self.assertEqual(
                self.call("observe", what="depth", args=args)["data"], self.backend.depth(camera)
            )
            self.assertIn("image_base64", self.call("observe", what="image", args=args)["data"])
        self.assertIn("error", self.call("observe", what="depth", args=dict(camera="unknown")))

        def pose():
            return self.call("observe", what="camera_info", args=dict(camera="wrist"))["data"][
                "extrinsics"
            ]["pos"]

        initial = pose()
        self.backend.pos[0] += 0.06
        self.assertAlmostEqual(pose()[0] - initial[0], 0.06)

    def test_observations(self):
        self.assertEqual(self.call("observe", what="state")["data"], self.backend.state())
        for camera in driver.CAMERAS:
            info = self.call("observe", what="camera_info", args=dict(camera=camera))["data"]
            self.assertEqual(set(info), {"camera", "width", "height", "intrinsics", "extrinsics"})
            k = info["intrinsics"]
            self.assertEqual(k, dict(fx=560, fy=560, cx=320, cy=240))
            pose = info["extrinsics"]
            r = pose["rot_world_from_cam"]
            for i, row in enumerate(r):
                for j, other in enumerate(r):
                    self.assertAlmostEqual(sum(a * b for a, b in zip(row, other)), float(i == j))
            # Project the bench centre using the shared -Z forward convention.
            delta = [a - b for a, b in zip([0.4, 0.0, 0.0], pose["pos"])]
            x, y, z = [sum(a * b for a, b in zip(axis, delta)) for axis in zip(*r)]
            self.assertLess(z, 0.0)
            self.assertTrue(0 < k["cx"] - x * k["fx"] / z < info["width"])
            self.assertTrue(0 < k["cy"] + y * k["fy"] / z < info["height"])
        self.assertIn("error", self.call("observe", what="camera_info", args={}))
        encoded = self.call("observe", what="image")["data"]["image_base64"]
        self.assertEqual(base64.b64decode(encoded, validate=True), b"\xff\xd8mock\xff\xd9")
        self.assertIn("error", self.call("observe", what="image", args={"camera": "unknown"}))
        self.assertIn("error", self.call("observe", what="state", args={"private": True}))

    def test_torn_and_eof(self):
        out = io.StringIO()
        request = json.dumps(dict(id=4, op="start", **PROBE)).encode()
        with (
            patch.object(driver.select, "select", return_value=([0], [], [])),
            patch.object(driver.os, "read", side_effect=[b'{"id":\n' + request + b"\n", b""]),
        ):
            driver.serve(self.driver, out)
        hello, error, start = map(json.loads, out.getvalue().splitlines())
        self.assertEqual(hello, dict(driver.HELLO, collision_geometry="primitive_fallback"))
        self.assertEqual(error, {"error": "invalid json"})
        self.assertEqual(start, {"id": 4, "goal_id": "1"})
        self.assertEqual(self.backend.holds, 1)

    def test_clutter_metadata(self):
        for tier in ("none", "light", "dense"):
            options = SimpleNamespace(clutter=tier, seed=13)
            self.backend.spec = driver.compile_scene("default", options=options)
            out = io.StringIO()
            with (
                patch.object(driver.select, "select", return_value=([0], [], [])),
                patch.object(driver.os, "read", return_value=b""),
            ):
                driver.serve(self.driver, out)
            caps = json.loads(out.getvalue())["capabilities"]
            self.assertNotIn("clutter", driver.HELLO["capabilities"])
            stream = io.StringIO()
            log = driver.PhysicsLog(
                stream, self.backend.collision_geometry, self.backend.spec.get("_clutter")
            )
            grip = dict(holding_id=None, width_m=0.08, normal_n=[0, 0])
            state = dict(time_s=0, tcp={}, qd=[], gripper=grip, fixtures=[])
            for _ in range(2):
                log.write(state, [], False, False, False, [0, 0])
            first, second = map(json.loads, stream.getvalue().splitlines())
            self.assertFalse({"clutter", "seed"} & second.keys())
            if tier == "none":
                self.assertNotIn("clutter", caps)
                self.assertFalse({"clutter", "seed"} & first.keys())
            else:
                self.assertEqual(caps["clutter"], {"tier": tier, "seed": 13})
                self.assertEqual((first["clutter"], first["seed"]), (tier, 13))

    def test_private_frames(self):
        out = io.StringIO()
        log = driver.PhysicsLog(out, "menagerie_mesh")
        for i in range(2):
            grip = dict(holding_id=None if i else "block", width_m=0.03, normal_n=[1.0, 1.0])
            state = dict(
                time_s=i * 0.01,
                qd=[0.0] * 9,
                tcp=dict(pos=[0.4, 0, 0.2]),
                gripper=grip,
                fixtures=[dict(id="slider", q=0.2 - i * 0.1)],
            )
            obj = dict(
                id="block",
                pos=[0.4, 0, 0.1],
                bottom_z_m=0.07,
                pre_speed_mps=0.2,
                tilt_deg=1.0,
                max_contact_n=2.0,
                hand_contacts_n={} if i else {"left": 1.0},
            )
            log.write(state, [obj], True, False, bool(i), [1.0, -2.0])
        self.assertTrue(out.getvalue().endswith("\n"))
        a, b = map(json.loads, out.getvalue().splitlines())
        self.assertEqual(a["collision_geometry"], "menagerie_mesh")
        self.assertEqual(a["projected_finger_forces_n"], [1.0, -2.0])
        self.assertEqual([a["step"], b["step"]], [1, 2])
        self.assertEqual(b["time_s"], b["sim_s"])
        self.assertEqual(b["fixtures"][0]["peak"], 0.2)
        self.assertEqual(b["release_events"], [dict(id="block", bottom_z_m=0.07)])
        self.assertTrue(
            {"tcp", "holding_id", "gripper", "keepout_violated", "static_collision", "braking"}
            <= a.keys()
        )
        self.assertTrue(
            {
                "id",
                "pos",
                "tilt_deg",
                "pre_speed_mps",
                "max_contact_n",
                "hand_contacts_n",
                "hand_contact_n",
            }
            <= a["objects"][0].keys()
        )


if __name__ == "__main__":
    unittest.main()
