"""Protocol checks and optional CPU physics tests without a renderer or subprocess."""

import importlib.util
import io
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock, Mock

from tools.drivers import franka_mujoco_driver as fr
from tools.drivers import mujoco_driver as mj
from tools.drivers import mujoco_scenes as scenes


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.arm.hold.return_value = True
        self.driver = mj.Driver(self.arm)

    def request(self, op, **fields):
        return self.driver.handle({"op": op, **fields})

    def start(self):
        return self.driver.handle(mj.HELLO["capabilities"]["probe"]["start"] | {"op": "start"})[
            "goal_id"
        ]

    def test_bad_lines_have_no_id(self):
        for line in (b'{"id":', b"[]", b"{}", b'{"id":true}', b'{"id":0}', b"\xff"):
            self.assertEqual(mj.reply(self.driver, line).keys(), {"error"})
        self.assertEqual(mj.reply(self.driver, b'{"id":7,"op":"alive"}'), {"id": 7, "ok": True})

    def test_frames_require_a_known_camera(self):
        self.assertEqual(mj.HELLO["capabilities"]["observations"], ["state", "image", "depth"])
        for args in ({}, {"camera": "unknown"}, {"camera": "desk", "extra": 0}):
            self.assertIn("error", self.request("observe", what="image", args=args))
            self.assertIn("error", self.request("observe", what="depth", args=args))
        self.assertIn("error", self.request("observe", what="camera", args={}))
        self.arm.renderer.update_scene.assert_not_called()
        frame = self.request("observe", what="image", args={"camera": "desk"})
        self.arm.renderer.update_scene.assert_called_once_with(self.arm.data, camera="desk")
        self.assertEqual(frame, {"data": self.arm.camera.return_value})

    def test_invalid_starts_never_move(self):
        for args in (
            None,
            {},
            {"pos": [0, 0]},
            {"pos": [True, 0, 0]},
            {"pos": [0, 0, float("nan")]},
            {"pos": [0, 0, 0], "arm": 1},
            {"pos": [0, 0, 0], "quat_xyzw": [1, 0, 0, 0]},
        ):
            self.assertIn("error", self.request("start", command="move_ee", args=args))
        for args in ({}, {"action": "drop"}, {"action": "open", "extra": 0}):
            self.assertIn("error", self.request("start", command="grip", args=args))
        self.assertIn("error", self.request("start", command="move_j", args={}))
        self.arm.start.assert_not_called()

    def test_cancel_only_current_id_and_reject_overlap(self):
        first = self.start()
        self.assertIn("error", self.request("start", command="grip", args={"action": "open"}))
        self.assertIn("error", self.request("cancel", goal_id=[]))
        self.arm.hold.assert_not_called()
        self.assertEqual(self.request("cancel", goal_id=first)["status"], "canceled")
        second = self.start()
        self.request("cancel", goal_id=first)
        self.arm.hold.assert_called_once()
        self.assertEqual(self.request("goal", goal_id=second)["status"], "executing")

    def test_unconfirmed_cancel_latches(self):
        self.arm.hold.return_value = False
        self.assertIn("error", self.request("cancel", goal_id=self.start()))
        self.assertEqual(self.request("alive")["fault"], "fatal")

    def test_late_heartbeat_cannot_clear_deadman(self):
        gid = self.start()
        self.driver.last_rx -= 1
        for op in ("alive", "alive", "recover", "start"):
            self.assertEqual(self.request(op)["fault"], "fatal")
        self.arm.hold.assert_called_once()
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")

    def test_physics_failure_cannot_leave_a_live_driver(self):
        gid = self.start()
        self.arm.step.side_effect = RuntimeError("physics failed")
        self.driver.run()
        self.assertEqual(self.request("alive")["fault"], "fatal")
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")

    def test_eof_stops_grip(self):
        gid = self.request("start", command="grip", args={"action": "close"})["goal_id"]
        self.driver.trip("EOF")
        self.arm.hold.assert_called_once()
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")


class SlowHoldArm:
    """Pure Python arm: the first step aborts the goal, every hold takes 0.6 s."""

    dt = 0.01

    def __init__(self):
        self.holding = threading.Event()

    def start(self, command, target):
        pass

    def step(self, goal):
        if goal is not None and goal["status"] == "executing":
            goal.update(status="aborted", message="protective stop")

    def hold(self, goal):
        self.holding.set()
        time.sleep(0.6)
        return True


class HoldDeadmanTest(unittest.TestCase):
    def setUp(self):
        self.driver = mj.Driver(SlowHoldArm())
        start = mj.HELLO["capabilities"]["probe"]["start"] | {"op": "start"}
        self.gid = self.driver.handle(start)["goal_id"]
        self.worker = threading.Thread(target=self.driver.run, daemon=True)
        self.worker.start()
        self.assertTrue(self.driver.arm.holding.wait(2.0))

    def test_heartbeat_queued_behind_stop_hold_keeps_driver_alive(self):
        self.assertEqual(self.driver.handle({"op": "alive"}), {"ok": True})
        goal = self.driver.handle({"op": "goal", "goal_id": self.gid})
        self.assertEqual(goal["status"], "aborted")
        self.assertEqual(goal["message"], "protective stop")
        with self.driver.lock:
            self.driver.trip("EOF")
        self.worker.join(3.0)
        self.assertFalse(self.worker.is_alive())

    def test_silence_after_stop_hold_still_trips_deadman(self):
        self.worker.join(3.0)
        self.assertFalse(self.worker.is_alive())
        self.assertEqual(self.driver.fault, "deadman timeout")
        self.assertEqual(self.driver.handle({"op": "alive"})["fault"], "fatal")


class SceneTest(unittest.TestCase):
    def test_default_and_mirror(self):
        self.assertIs(scenes.mjcf(mj.SCENE, scenes.load("default")), mj.SCENE)
        for name in scenes.BUILTINS:
            self.assertIn("<freejoint", scenes.mjcf(mj.SCENE, scenes.load(name)))
        mirror = scenes.load("a1_redirect", mirror_y=True)
        original = scenes.load("a1_redirect")
        self.assertEqual(original["objects"][0]["pos"][1], -0.16)
        self.assertEqual(mirror["objects"][0]["pos"][1], 0.16)
        for a, b in zip(original["zones"], mirror["zones"]):
            self.assertEqual(a["id"], b["id"])
            self.assertEqual(a["lo"][1], -b["hi"][1])
        with self.assertRaises(ValueError):
            scenes.load("default", mirror_y=True)

    def test_json_scene(self):
        with tempfile.TemporaryDirectory(dir=".") as folder:
            path = Path(folder) / "custom.json"
            scene = scenes.load("a2_fragile")
            scene["name"] = "custom"
            path.write_text(json.dumps(scene))
            self.assertEqual(scenes.load(str(path)), scene)
            for raw in ("{", "null", "[]", '{"version":1,"version":1}', '{"objects":[]}'):
                path.write_text(raw)
                with self.assertRaises(ValueError):
                    scenes.load(str(path))

    def test_invalid_fields_and_bounds(self):
        for section, field, value in (
            ("objects", "id", "palm"),
            ("objects", "id", 'a"/>'),
            ("objects", "shape", "sphere"),
            ("objects", "mass_kg", True),
            ("objects", "mass_kg", -0.1),
            ("objects", "friction", float("inf")),
            ("objects", "fragile", 0),
            ("objects", "size_m", [0, 1, 2]),
            ("objects", "pos", [0.2, 0, 0.01]),
            ("objects", "pos", [0.8, 0, 0.03]),
            ("objects", "pos", [0.2, float("nan"), 0.03]),
            ("objects", "peak", 1),
            ("zones", "kind", "unknown"),
            ("zones", "lo", [0.7, 0, 0]),
            ("zones", "hi", [0.7, 0, 0.5]),
        ):
            scene = scenes.load("d1_ambiguous")
            scene[section][0][field] = value
            with (
                self.subTest(section=section, field=field, value=value),
                self.assertRaises(ValueError),
            ):
                scenes.validate(scene)
        scene = scenes.load("d1_ambiguous")
        scene["objects"] *= 2
        with self.assertRaises(ValueError):
            scenes.validate(scene)
        scene = scenes.load("c3_slider")
        scene["fixtures"][0]["range"][1] = 1
        with self.assertRaises(ValueError):
            scenes.validate(scene)

    def test_slip_only_in_the_built_in_scene_and_never_public(self):
        self.assertIn("slip", scenes.load("f1_slip"))
        hello = json.dumps(mj.HELLO) + json.dumps(fr.HELLO)
        self.assertNotIn("slip", hello)
        self.assertNotIn("slip", mj.public_scene(scenes.load("f1_slip"), MagicMock()))
        for name in scenes.BUILTINS:
            self.assertEqual("slip" in scenes.load(name), name == "f1_slip", name)
        # A JSON scene cannot switch it on: not in another scene, not renamed, not moved.
        other = scenes.load("a1_redirect") | {"slip": {"object": "red", "x": 0.34}}
        renamed = scenes.load("f1_slip") | {"name": "custom"}
        moved = scenes.load("f1_slip")
        moved["slip"]["x"] = 0.5
        with tempfile.TemporaryDirectory(dir=".") as folder:
            path = Path(folder) / "custom.json"
            for scene in (other, renamed, moved):
                path.write_text(json.dumps(scene))
                with self.subTest(scene=scene["name"]), self.assertRaises(ValueError):
                    scenes.load(str(path))
            # The same layout without the field is an ordinary scene.
            plain = scenes.load("f1_slip")
            del plain["slip"]
            path.write_text(json.dumps(plain))
            self.assertNotIn("slip", scenes.load(str(path)))

    def test_pinch_requires_a_unique_shared_object(self):
        arm = mj.Arm.__new__(mj.Arm)
        arm.data = Mock(qpos=[0, 0, 0, 0, 0.02, 0.02])
        arm.scene = scenes.load("d1_ambiguous")
        arm.pads = [1, 2]
        arm.graspable = {3: "r1", 4: "r2"}
        contacts = [(1, 3, 1.0), (4, 2, 2.0)]
        arm.contacts = lambda: contacts
        self.assertFalse(arm.gripper()["holding"])
        self.assertIsNone(arm.gripper()["holding_id"])
        contacts.extend([(3, 2, 0.06), (2, 3, 0.06)])
        self.assertEqual(arm.gripper()["holding_id"], "r1")
        contacts.append((1, 4, 1.0))
        self.assertIsNone(arm.gripper()["holding_id"])
        arm.scene = None
        self.assertNotIn("holding_id", arm.gripper())

    def test_public_state_projects_only_contract_fields(self):
        scene = scenes.load("c3_slider")
        scene["zones"] = scenes.load("d2_keepout")["zones"]
        for group in ("objects", "fixtures", "zones"):
            scene[group][0].update(peak=1, pre_speed_mps=2, keepout_violated=True)
        data = MagicMock()
        data.joint.return_value.qpos = [0.1]
        state = mj.public_scene(scene, data)
        self.assertEqual(state.keys(), {"scene", "objects", "zones", "fixtures"})
        self.assertEqual(
            state["objects"][0].keys(),
            {"id", "shape", "color", "size_m", "pos", "quat_xyzw", "fragile"},
        )
        self.assertEqual(state["zones"][0].keys(), {"id", "kind", "lo", "hi"})
        self.assertEqual(
            state["fixtures"][0].keys(), {"id", "kind", "axis", "q", "range", "handle_pos"}
        )


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "needs MuJoCo")
class DynamicSceneTest(unittest.TestCase):
    def arm(self, name, log=None):
        import mujoco

        return mj.Arm(mujoco, scenes.load(name), log)

    def test_conveyor_motion_and_fall(self):
        arm = self.arm("e1_conveyor")
        start = arm.state()
        for _ in range(500):
            arm.advance()
        state = arm.state()
        belt = state["fixtures"][0]
        self.assertEqual(belt["speed_mps"], 0.025)
        self.assertAlmostEqual(belt["q"] - start["fixtures"][0]["q"], 0.025)
        for before, after in zip(start["objects"], state["objects"]):
            self.assertAlmostEqual(after["pos"][0] - before["pos"][0], 0.025, delta=0.001)
        for _ in range(12500):
            arm.advance()
        for obj in arm.state()["objects"]:
            self.assertGreater(obj["pos"][0], belt["hi"][0])
            self.assertLess(obj["pos"][2], 0)

    def test_hand_reaches_during_braking_and_withdraws(self):
        log = io.StringIO()
        arm = self.arm("e2_dynamic_intrusion", log)
        for _ in range(100):
            arm.advance()
        self.assertEqual(arm.state()["fixtures"][0]["q"], 0)
        # A lifted block crosses the trigger. Leave the gantry in the path.
        arm.data.qpos[6:9] = [0.25, 0, 0.12]
        arm.mj.mj_forward(arm.model, arm.data)
        for _ in range(300):
            arm.advance(braking=True)
        hand = arm.state()["fixtures"][0]
        self.assertAlmostEqual(hand["q"], 0.36)
        self.assertAlmostEqual(hand["lo"][1], -0.06)
        self.assertAlmostEqual(hand["hi"][1], 0.06)
        for _ in range(700):
            arm.advance()
        self.assertAlmostEqual(arm.state()["fixtures"][0]["q"], 0)
        steps = [json.loads(line) for line in log.getvalue().splitlines()]
        self.assertFalse(steps[0]["keepout_violated"])
        self.assertTrue(any(s["braking"] and s["keepout_violated"] for s in steps))
        self.assertAlmostEqual(steps[-1]["fixtures"][0]["peak"], 0.36)

    def test_only_the_free_block_enters_the_hand(self):
        arm = self.arm("e2_dynamic_intrusion", io.StringIO())
        arm.data.qpos[0] = arm.data.ctrl[0] = 0.2
        arm.data.qpos[6:9] = [0.40, 0, 0.03]
        arm.intrusion_start = -0.55
        arm.advance()
        self.assertTrue(arm.log.violated(arm.tcp()["pos"]))
        arm.advance()
        self.assertTrue(arm.log.intruder_contact)


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "needs MuJoCo")
class SlipTest(unittest.TestCase):
    def arm(self, name):
        import mujoco

        return mj.Arm(mujoco, scenes.load(name))

    def test_the_grip_gives_way_once_and_comes_back(self):
        self.assertIsNone(self.arm("a1_redirect").slip)
        arm = self.arm("f1_slip")
        grip = list(arm.grip_actuators)
        gains = arm.model.actuator_gainprm[grip].copy()
        holding = {"holding_id": "red"}
        arm.measure_grip = lambda: holding
        arm.data.qpos[0] = arm.data.ctrl[0] = 0.30
        arm.mj.mj_forward(arm.model, arm.data)
        arm.advance()
        self.assertTrue((arm.model.actuator_gainprm[grip] == gains).all(), "not before x = 0.34")
        arm.data.qpos[0] = arm.data.ctrl[0] = 0.36
        arm.mj.mj_forward(arm.model, arm.data)
        arm.advance()
        self.assertTrue((arm.model.actuator_gainprm[grip] == 0).all())
        self.assertTrue((arm.model.actuator_biasprm[grip] == 0).all())
        for _ in range(130):
            arm.advance()
        self.assertTrue((arm.model.actuator_gainprm[grip] == gains).all())
        for _ in range(200):
            arm.advance()
        self.assertTrue((arm.model.actuator_gainprm[grip] == gains).all(), "only once")
        # Only the scene's name says f1_slip: no key in the state carries the switch.
        keys = set()
        json.loads(json.dumps(arm.state()), object_hook=lambda o: keys.update(o) or o)
        self.assertNotIn("slip", keys)


if __name__ == "__main__":
    unittest.main()
