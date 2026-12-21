"""Room protocol, scene and safety checks without Kit or a GPU."""

import io
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

from tools.drivers import isaac_room_driver as driver


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.backend = Mock()
        self.backend.arm.hello.side_effect = lambda hello: hello
        self.backend.hold.return_value = True
        self.driver = driver.Driver(self.backend, clock=lambda: self.now)
        self.probe = self.driver.hello["capabilities"]["probe"]

    def call(self, op, **fields):
        return self.driver.request(dict(id=1, op=op, **fields))

    def test_contract_and_conflicts(self):
        self.assertEqual(self.driver.hello["capabilities"], driver.mobile.HELLO["capabilities"])
        self.assertEqual(self.driver.hello["deadman_ms"], 500)
        self.assertEqual(self.driver.cameras, ("head", "left_wrist", "right_wrist"))
        commands = [
            ("drive", self.probe["start"]["args"]),
            ("set_torso", dict(height_m=0.35)),
            ("look_head", dict(yaw_rad=0.2, pitch_rad=0.0)),
            ("grip", self.probe["conflict"]["args"]),
            ("move_ee", dict(arm="left", pos=[0.2, 0.2, 0.9])),
            ("move_j", dict(arm="left", q=[0] * 7)),
        ]
        for first_cmd, first_args in commands:
            goal = self.call("start", command=first_cmd, args=first_args)
            self.assertIn("goal_id", goal)
            for second_cmd, second_args in commands:
                self.assertEqual(
                    self.call("start", command=second_cmd, args=second_args)["error"], "busy"
                )
            self.assertEqual(self.call("cancel", goal_id=goal["goal_id"])["status"], "canceled")

    def test_limits(self):
        for command, args in [
            ("set_torso", dict(height_m=-0.001)),
            ("set_torso", dict(height_m=driver.room.STROKE + 0.001)),
            ("set_torso", dict(height_m=math.nan)),
            ("set_torso", dict(height_m=True)),
            ("set_torso", dict(height_m=0.2, extra=1)),
            ("drive", dict(forward_m=0.50001, turn_rad=0)),
            ("drive", dict(forward_m=0, turn_rad=-math.pi / 2 - 1e-6)),
            ("look_head", dict(yaw_rad=1.01, pitch_rad=0)),
            ("look_head", dict(yaw_rad=0, pitch_rad=-0.801)),
            ("look_head", dict(yaw_rad=0, pitch_rad=0.351)),
            ("move_ee", dict(arm="left", pos=[0, math.nan, 1])),
            ("move_j", dict(arm="both", q=[0] * 7)),
        ]:
            self.assertIn("error", self.call("start", command=command, args=args))
        self.backend.start.assert_not_called()

    def test_internal_hold_and_deadman(self):
        def finish():
            self.now += 0.9
            self.backend.arm.on_hold()
            return dict(status="succeeded")

        self.call("start", **self.probe["start"])
        self.backend.advance.side_effect = finish
        self.driver.tick()
        self.assertTrue(self.call("alive")["ok"])
        self.call("start", **self.probe["start"])
        self.now += 0.501
        self.driver.tick()
        self.assertEqual(self.call("alive")["fault"], "fatal")
        self.backend.hold.assert_called_once()

    def test_idle_render_does_not_mask_silence_during_motion(self):
        def slow_read(camera):
            self.now += 0.7
            return b"jpeg"

        self.backend.image.side_effect = slow_read
        for active in (False, True):
            if active:
                self.call("start", **self.probe["start"])
            self.call("observe", what="image", args={"camera": "head"})
            self.driver.watchdog()
            self.assertEqual(self.driver.fault, "fatal" if active else None)

    def test_camera_names_and_depth(self):
        for name in self.driver.cameras:
            self.backend.depth.return_value = dict(camera=name, encoding="png16")
            reply = self.call("observe", what="depth", args=dict(camera=name))
            self.assertEqual(reply["data"]["camera"], name)
        for args in ({}, dict(camera="desk"), dict(camera="head", foo=1)):
            self.assertIn("error", self.call("observe", what="image", args=args))

    def test_fault_only_once(self):
        backend = object.__new__(driver.RoomBackend)
        backend.arm = arm = Mock(command="drive", inject=True, fault_once=True, duration=2.0)
        arm.track.return_value = 0.1
        backend.step = Mock()
        backend.hit = None
        with self.assertRaises(driver.isaac.ProtectiveStop):
            backend.advance()
        self.assertFalse(arm.fault_once)
        self.assertEqual(backend.advance()["status"], "executing")

    def test_command_requires_confirmed_hold(self):
        backend = object.__new__(driver.RoomBackend)
        backend.arm = arm = Mock(command="drive", inject=False, duration=1.0)
        arm.track.return_value = 1.0
        backend.step = Mock()
        backend.hit = None
        backend.hold = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "hold"):
            backend.advance()
        arm.on_hold.assert_not_called()

    def test_collision(self):
        backend = object.__new__(driver.RoomBackend)
        backend.arm = r = Mock(
            robot_geoms={1, 2, 7},
            supports={7},
            floor=8,
            bimanual_geoms={2},
            finger_geoms={2},
            palm_geoms=set(),
            carried={"can"},
            graspable={3: "can", 4: "bottle"},
            handles={5},
            driving=True,
            lifting=False,
        )
        self.assertIsNone(backend.collision([(7, 8)]))
        self.assertIsNone(backend.collision([(2, 3)]))
        self.assertTrue(backend.collision([(2, 4)]))
        self.assertTrue(r.base_collision)
        self.assertFalse(r.static_collision)
        self.assertTrue(backend.collision([(6, 3)]))
        self.assertTrue(r.static_collision)
        r.driving = False
        r.lifting = True
        self.assertIsNone(backend.collision([(2, 3)]))
        self.assertTrue(backend.collision([(2, 4)]))
        self.assertTrue(backend.collision([(6, 3)]))
        r.lifting = False
        self.assertIsNone(backend.collision([(2, 5)]))
        self.assertTrue(backend.collision([(1, 6)]))


class SceneTest(unittest.TestCase):
    def test_cache_all_or_nothing(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, EFFERENT_G1_ASSETS=tmp):
            self.assertIsNone(driver.cache())
            driver.skeleton(Path(tmp))
            self.assertIsNone(driver.cache())
            tree = ET.fromstring(driver.room.mjcf(driver.room.load_scene(), Path(tmp)))
            self.assertFalse(list(tree.iter("mesh")))
            for side in driver.ARMS:
                self.assertIsNotNone(tree.find(f".//site[@name='{side}_tcp']"))

    def test_body_frame_after_turn_and_torso_lift(self):
        r = object.__new__(driver.Planner)
        r.pose = Mock()
        r.pose.__getitem__ = Mock(return_value=Mock())
        r.pose[:3].tolist.return_value = driver.room.STATIONS["shelf"]
        r.lift = SimpleNamespace(qpos=[0.0])
        point = [*driver.room.world("shelf", 0.32, 0.18), 0.8]
        r.check_box("left", point)
        with self.assertRaises(ValueError):
            r.check_box("right", point)
        # Floor pickup reach when torso is lowered to height_m = 0.0 (lift qpos = -STROKE).
        r.lift = SimpleNamespace(qpos=[-driver.room.STROKE])
        floor_point = [*driver.room.world("shelf", 0.32, 0.18), 0.03]
        r.check_box("left", floor_point)

    def test_set_torso_rate_cap(self):
        backend = object.__new__(driver.RoomBackend)
        backend.lift_dadr = 0
        lift = SimpleNamespace(qpos=[0.0])
        qvel = [0.0]
        ctrl = [0.0]

        def motion(t):
            ctrl[0] = -min(driver.room.STROKE, t * driver.mobile.LIFT_SPEED)

        backend.arm = SimpleNamespace(
            command="set_torso",
            lift=lift,
            lift_ctrl=0,
            _motion=motion,
            data=SimpleNamespace(ctrl=ctrl, qvel=qvel),
        )
        backend.setpoint(driver.DT)
        self.assertLessEqual(abs(qvel[0]), 0.05)
        self.assertAlmostEqual(lift.qpos[0], -driver.mobile.LIFT_SPEED * driver.DT, places=7)

    def test_moving_links_follow_the_camera(self):
        backend = object.__new__(driver.RoomBackend)
        backend.apple = None
        backend.visuals = {}
        backend.mounts = {"head": Mock()}
        backend.aim = Mock()
        backend.arm = SimpleNamespace(
            data=SimpleNamespace(xpos={7: [-0.14, -0.20, 0.836]}, xquat={7: [0.83, 0.0, 0.0, 0.56]})
        )
        backend.F = SimpleNamespace(Vec3d=lambda *v: v, Quatf=lambda *v: v)
        pos, rot = Mock(), Mock()
        backend.ids, backend.link_ops = [7], [(pos, rot)]
        backend.sync_visuals()
        pos.Set.assert_called_once_with((-0.14, -0.20, 0.836))
        rot.Set.assert_called_once_with((0.83, 0.0, 0.0, 0.56))
        backend.aim.assert_called_once_with("head")

    def test_log(self):
        output = io.StringIO()
        r = SimpleNamespace(scene=driver.room.load_scene(), collision_geometry="primitive_fallback")
        log = driver.PhysicsLog(r, output, "nominal", 7)
        log.emit(dict(step=1))
        meta, frame = map(json.loads, output.getvalue().splitlines())
        self.assertEqual(
            meta,
            dict(
                scene="default",
                mobile_base=True,
                kinematic_base=True,
                seed=7,
                perturb="nominal",
                collision_geometry=r.collision_geometry,
            ),
        )
        self.assertEqual(frame["collision_geometry"], r.collision_geometry)

    def test_warmup(self):
        with (
            patch.object(sys, "argv", ["driver", "--warmup", "--visual-dr", "--seed", "7"]),
            patch.object(driver.isaac, "run") as run,
        ):
            driver.main()
        args, stream, scene, backend, protocol = run.call_args.args
        self.assertTrue(args.visual_dr)
        self.assertEqual(args.seed, 7)
        self.assertIn("glass_cup", {o["id"] for o in scene["objects"]})
        self.assertEqual(len(scene["objects"]), 10)
        self.assertEqual(backend, driver.RoomBackend)
        self.assertEqual(protocol, driver.Driver)
        with stream as log:
            self.assertIsNone(log)
