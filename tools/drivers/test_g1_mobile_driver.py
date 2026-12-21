"""Offline protocol checks and opt-in fixed-step room simulations."""

import base64
import io
import json
import math
import os
import unittest
from unittest.mock import Mock, patch

from tools.drivers import g1_mobile_mujoco_driver as mobile
from tools.drivers import room_scenes as room


class ProtocolTest(unittest.TestCase):
    def test_contract(self):
        caps = mobile.HELLO["capabilities"]
        self.assertNotIn("mobile_base", caps)
        self.assertNotIn("room_stations", caps)
        self.assertEqual(
            {c["name"]: (c["resumable"], c["result_key"]) for c in caps["commands"]},
            dict(
                move_j=(True, None),
                move_ee=(True, None),
                grip=(True, "gripper"),
                drive=(False, "base"),
                look_head=(True, "head"),
            ),
        )
        self.assertEqual(caps["probe"]["start"]["command"], "drive")
        self.assertEqual(mobile.HELLO["deadman_ms"], 500)

    def test_finite_commands(self):
        for sign in (-1, 1):
            mobile.parse("drive", dict(forward_m=sign * 0.5, turn_rad=sign * (math.pi / 2 + 1e-9)))
            mobile.parse("look_head", dict(yaw_rad=sign, pitch_rad=0.35 if sign > 0 else -0.8))
        for command, args in [
            ("drive", dict(forward_m=0.500001, turn_rad=0)),
            ("drive", dict(forward_m=0, turn_rad=-math.pi / 2 - 2e-9)),
            ("look_head", dict(yaw_rad=1.001, pitch_rad=0)),
            ("look_head", dict(yaw_rad=0, pitch_rad=-0.81)),
            ("look_head", dict(yaw_rad=0, pitch_rad=0.351)),
            ("move_ee", dict(arm="left", pos=[1, 2, 3], quat_xyzw=[0] * 4)),
        ]:
            for value in (
                args,
                {},
                dict(args, extra=1),
                *[dict(args, **{next(iter(args)): v}) for v in (True, None, math.nan, math.inf)],
            ):
                with self.assertRaises(ValueError):
                    mobile.parse(command, value)

    def test_busy_in_both_directions(self):
        driver = mobile.Driver(Mock())
        drive = dict(command="drive", args=dict(forward_m=0.1, turn_rad=0))
        for command, args in [
            ("move_j", dict(arm="left", q=[0] * 7)),
            ("move_ee", dict(arm="left", pos=[0, 0.2, 0.9])),
            ("grip", dict(arm="right", action="close")),
        ]:
            move = dict(command=command, args=args)
            for first, second in ((drive, move), (move, drive)):
                reply = driver.dispatch("start", first)
                self.assertIn("goal_id", reply)
                self.assertIn("error", driver.dispatch("start", second))
                self.assertEqual(driver.dispatch("cancel", reply)["status"], "canceled")

    def test_builtins_only(self):
        self.assertEqual(len(room.TASKS), 6)
        for name in ("r1", "room:default", '{"fault_once":true}', "room:../scene.json"):
            with self.assertRaises(ValueError):
                room.load_scene(name)
        for i, name in enumerate(room.TASKS, 1):
            scene = room.load_scene("room:" + name, 42)
            self.assertEqual(scene, room.load_scene("room:" + name, 42))
            self.assertNotEqual(scene, room.load_scene("room:" + name, 43))
            self.assertEqual(scene["fault_once"], i == 5)
            self.assertEqual(scene["drawer_q"] >= 0.16, i in (3, 6))
            self.assertEqual(len(scene["objects"]), [5, 4, 4, 2, 3, 10][i - 1])

    def _run_slow_post_goal_hold(self, clock, hold_s):
        arm = object.__new__(mobile.MobileRobot)
        arm.command = "drive"
        arm.duration = 0.1
        arm.inject = False
        arm.track = lambda _: 0.1
        arm.advance = lambda: None
        arm.feedback = lambda g: None
        arm.collision = lambda: None
        arm._motion = lambda _: None

        def slow_hold(_goal):
            clock[0] += hold_s
            return True

        arm.hold = slow_hold
        driver = mobile.Driver(arm)
        goal = {"status": "executing"}
        arm.step(goal)
        self.assertEqual(goal["status"], "succeeded")
        return driver

    def test_post_goal_hold_refreshes_watchdog(self):
        clock = [100.0]
        with patch.object(mobile.g1.time, "monotonic", side_effect=lambda: clock[0]):
            driver = self._run_slow_post_goal_hold(clock, 1.2)
            self.assertEqual(driver.last_rx, 101.2)
            reply = driver.handle({"op": "alive"})
            self.assertEqual(reply, {"ok": True})
            self.assertIsNone(driver.fault)

    def test_silence_after_post_goal_hold_still_trips_deadman(self):
        clock = [100.0]
        with patch.object(mobile.g1.time, "monotonic", side_effect=lambda: clock[0]):
            driver = self._run_slow_post_goal_hold(clock, 1.2)
            clock[0] += 0.51
            driver.watchdog(clock[0])
            self.assertEqual(driver.fault, ("fatal", "deadman timeout"))


@unittest.skipUnless(os.getenv("G1_MOBILE_LIVE") == "1", "requires MuJoCo and G1 assets")
class RoomTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco

    def setUp(self):
        self.enterContext(patch("time.sleep", lambda _: None))

    def robot(self, index=1, log=None, profile="nominal"):
        scene = room.load_scene("room:" + list(room.TASKS)[index - 1])
        self.r = mobile.MobileRobot(self.mj, scene, log, perturb=profile)
        self.driver = mobile.Driver(self.r)
        return self.r

    def goal(self, cmd, **args):
        r = self.r
        r.start(cmd, mobile.parse(cmd, args))
        goal = {"status": "executing"}
        for _ in range(int((r.duration + 1) / r.dt)):
            r.step(goal)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", (cmd, args, goal))
        self.assertTrue(r.still() if cmd in mobile.LIMITS else r.still(mobile.g1.SETTLED))
        return goal.get("result")

    def move(self, arm, pos):
        self.goal("move_ee", arm=arm, pos=pos)

    def grip(self, arm, action):
        return self.goal("grip", arm=arm, action=action)["holding_id"]

    def station(self, name):
        # Independent arm trials start at the surveyed pose with the same home joints.
        r = self.r
        r.pose[:3] = room.STATIONS[name]
        r.data.qpos[r.kin_q] = r.pose
        self.mj.mj_forward(r.model, r.data)
        for arm in mobile.g1.ARMS:
            r.arms[arm]["orient"] = r.tool(arm)
        self.assertIsNone(r.collision())

    def test_arm_success_needs_no_hold(self):
        r = self.robot()
        with patch.object(r, "hold", return_value=False) as hold:
            self.move("left", [*room.world("center", 0.36, 0.07), 0.83])
            self.grip("left", "close")
        hold.assert_not_called()
        self.assertIsNone(self.driver.fault)

    def test_cancel_confirms_active_goal(self):
        r = self.robot()
        d = self.driver
        reply = d.dispatch("start", dict(command="grip", args=dict(arm="left", action="close")))
        goal = d.active
        for _ in range(20):
            r.step(goal)
        with patch.object(r, "hold", wraps=r.hold) as hold:
            self.assertEqual(d.dispatch("cancel", reply)["status"], "canceled")
        hold.assert_called_once_with(goal)
        self.assertTrue(goal["confirmed"] and r.still())

    def test_repeatable_settling(self):
        for i in range(1, 7):
            with self.subTest(scene=i):
                runs = []
                for _ in range(2):
                    log = io.StringIO()
                    r = self.robot(i, log)
                    self.assertEqual(r.data.ncon, 0)
                    for _ in range(round(0.5 / r.dt)):
                        r.step(None)
                    runs.append((room.mjcf(r.scene), log.getvalue(), r.data.qpos.tobytes()))
                self.assertEqual(runs[0], runs[1])
                meta, *frames = map(json.loads, log.getvalue().splitlines())
                self.assertEqual(
                    meta,
                    dict(
                        scene=r.scene["name"],
                        seed=0,
                        perturb="nominal",
                        mobile_base=True,
                        kinematic_base=True,
                    ),
                )
                self.assertEqual(frames[-1]["t"], r.state()["time_s"])
                for frame in frames:
                    self.assertFalse(
                        frame["base_collision"] or frame["static_collision"] or frame["high_release"]
                    )
                    for o in r.scene["objects"]:
                        item = frame["objects"][o["id"]]
                        self.assertLess(math.dist(item["pos"], o["pos"]), 0.001)
                        self.assertLess(item["tilt_deg"], 1)
                self.assertTrue(r.still())

    def test_routes_through_center(self):
        # Both directions of every spoke cover every ordered pair via center.
        for i in range(1, 7):
            r = self.robot(i)
            center = room.STATIONS["center"]
            for name, pose in room.STATIONS.items():
                if name == "center":
                    continue
                for p, q in ((center, pose), (pose, center)):
                    yaw = math.atan2(q[1] - p[1], q[0] - p[0])
                    path = [p, (*p[:2], yaw), (*q[:2], yaw), q]
                    for start, end in zip(path, path[1:]):
                        delta = r.np.subtract(end, start)
                        delta[2] = math.remainder(delta[2], math.tau)
                        for u in r.np.linspace(0, 1, 401):
                            r.data.qpos[r.kin_q[:3]] = start + u * delta
                            self.mj.mj_forward(r.model, r.data)
                            self.assertFalse(
                                any(set(c.geom) & r.robot_geoms for c in r.data.contact),
                                (i, name, start, end, u),
                            )

    def test_pick_and_replace_every_item(self):
        for i in range(1, 7):
            for j in range(len(list(room.TASKS.values())[i - 1])):
                with self.subTest(scene=i, item=j):
                    r = self.robot(i)
                    if i == 5:
                        self.trigger_fault()
                    obj = r.scene["objects"][j]
                    self.station(obj["station"])
                    pos = obj["pos"]
                    arm = "left" if r.body_pos(pos)[1] > 0 else "right"
                    above = [*pos[:2], max(0.92, pos[2] + 0.08)]
                    self.move(arm, above)
                    self.move(arm, pos)
                    self.assertEqual(self.grip(arm, "close"), obj["id"])
                    self.move(arm, above)
                    body = r.data.body(obj["id"])
                    self.assertLess(math.dist(body.xpos, above), 0.005)
                    self.move(arm, [*pos[:2], pos[2] + 0.002])
                    self.assertIsNone(self.grip(arm, "open"))
                    self.assertLess(math.dist(body.xpos, pos), 0.005)

    def trigger_fault(self):
        d = self.driver
        d.dispatch("start", dict(command="drive", args=dict(forward_m=-0.01, turn_rad=0)))
        self.r.step(d.active)
        self.assertTrue(d.active["protective"])
        d.stop("aborted", d.active["message"], "recoverable")
        self.assertEqual(d.handle({"op": "alive"})["fault"], "recoverable")
        self.assertTrue(d.handle({"op": "recover"})["ok"])

    def test_fault_once(self):
        self.robot(5)
        self.trigger_fault()
        self.goal("drive", forward_m=-0.01, turn_rad=0.01)
        self.goal("drive", forward_m=0.01, turn_rad=0)

    def turn_to(self, yaw):
        delta = math.remainder(yaw - self.r.pose[2], math.tau)
        count = math.ceil(abs(delta) / (math.pi / 2))
        for _ in range(count):
            self.goal("drive", forward_m=0.0, turn_rad=delta / count)

    def navigate(self, station):
        x, y, yaw = room.STATIONS[station]
        dx, dy = x - self.r.pose[0], y - self.r.pose[1]
        self.turn_to(math.atan2(dy, dx))
        distance = math.hypot(dx, dy)
        count = math.ceil(distance / 0.5)
        for _ in range(count):
            self.goal("drive", forward_m=distance / count, turn_rad=0.0)
        self.turn_to(yaw)
        self.assertLess(math.dist(self.r.pose[:2], (x, y)), 1e-6)

    def test_carry_between_stations(self):
        for i, ident, arm, destination, pos in (
            (4, "glass_cup", "left", "coffee_table", [-0.96, -0.07, 0.732]),
            (1, "can_1", "left", "trash_bin", [0.12, -1.105, 0.715]),
            (1, "book_1", "right", "shelf", [-0.075, 1.16, 0.959]),
        ):
            with self.subTest(item=ident):
                log = io.StringIO() if i == 4 else None
                r = self.robot(i, log)
                obj = next(o for o in r.scene["objects"] if o["id"] == ident)
                source = obj["station"]
                self.station(source)
                above = [*obj["pos"][:2], 0.92]
                self.move(arm, above)
                self.move(arm, obj["pos"])
                self.assertEqual(self.grip(arm, "close"), ident)
                self.move(arm, above)
                self.move(arm, [*room.world(source, 0.32, 0.18 if arm == "left" else -0.18), 1.025])
                if source != "center":
                    self.navigate("center")
                self.navigate(destination)
                self.assertEqual(r.measure_grip(arm)["holding_id"], ident)
                self.move(arm, [*pos[:2], max(0.92, pos[2] + 0.08)])
                self.move(arm, pos)
                self.assertIsNone(self.grip(arm, "open"))
                self.assertLess(math.dist(r.data.body(ident).xpos, pos), 0.006)

                if log:
                    log.seek(0)
                    next(log)
                    for line in log:
                        frame = json.loads(line)
                        cup = frame["objects"][ident]
                        self.assertFalse(
                            frame["base_collision"] or frame["static_collision"] or frame["high_release"]
                        )
                        self.assertLess(cup["tilt_deg"], 15)
                        self.assertLessEqual(cup["other_n"], 6)

    def test_drawer_and_storage_targets(self):
        r = self.robot(3)
        self.station("desk")
        for target in (0, 0.162, 0):
            f = r.fixture()
            p = f["handle_pos"]
            self.move("left", [*p[:2], 0.90])
            self.move("left", p)
            self.assertEqual(self.grip("left", "close"), "desk_drawer")
            p[0] += f["q"] - target
            self.move("left", p)
            self.grip("left", "open")
            self.move("left", [*p[:2], 0.90])
            self.assertAlmostEqual(r.fixture()["q"], target, delta=0.002)
        for name, arm, pos in [
            ("trash_bin", "left", [0.12, -1.105, 0.715]),
            ("trash_bin", "right", [-0.06, -1.105, 0.704]),
            ("trash_bin", "right", [-0.165, -1.105, 0.704]),
            ("desk", "left", [1.01, -0.01, 0.763]),
            ("desk", "right", [1.01, -0.478, 0.772]),
            ("shelf", "right", [-0.075, 1.16, 0.959]),
            ("shelf", "left", [-0.335, 1.16, 0.759]),
            ("coffee_table", "right", [-0.96, 0.07, 0.746]),
            ("coffee_table", "left", [-0.96, -0.07, 0.732]),
        ]:
            with self.subTest(target=pos):
                self.robot(2)
                self.station(name)
                self.move(arm, [*pos[:2], max(0.92, pos[2] + 0.08)])
                self.move(arm, pos)

    def test_cameras(self):
        from PIL import Image
        from tools.drivers.depth import decode_png16

        r = self.robot(4, profile="harsh")

        def observe(cam, what):
            self.driver.last_rx = mobile.g1.time.monotonic()
            return self.driver.handle(dict(op="observe", what=what, args=dict(camera=cam)))["data"]

        before = observe("head", "camera_info")
        self.assertEqual(
            self.goal("look_head", yaw_rad=0.5, pitch_rad=-0.25), dict(yaw_rad=0.5, pitch_rad=-0.25)
        )
        self.assertNotEqual(before, observe("head", "camera_info"))
        with self.mj.Renderer(r.model, height=480, width=640) as r.renderer:
            for cam in r.cameras:
                info = observe(cam, "camera_info")
                self.assertEqual(info["extrinsics"]["pos"], r.data.cam(cam).xpos.tolist())
                rgb = Image.open(io.BytesIO(base64.b64decode(observe(cam, "image")["image_base64"])))
                self.assertEqual(rgb.size, (640, 480))
                depth = observe(cam, "depth")
                self.assertEqual((depth["encoding"], depth["scale_m"]), ("png16", 0.001))
                z = decode_png16(base64.b64decode(depth["depth_png_base64"]))
                self.assertEqual(z.shape, (480, 640))
                self.assertGreater(z.max(), 0)

    def test_collision_and_deadman(self):
        log = io.StringIO()
        r = self.robot(log=log)
        d = self.driver
        d.dispatch("start", dict(command="drive", args=dict(forward_m=0.5, turn_rad=0)))
        for _ in range(2501):
            r.step(d.active)
            if d.active["status"] == "aborted":
                break
        self.assertTrue(d.active["protective"])
        self.assertTrue(json.loads(log.getvalue().splitlines()[-1])["base_collision"])
        goal = d.active
        with patch.object(r, "hold", wraps=r.hold) as hold:
            self.assertTrue(d.stop("aborted", goal["message"], "recoverable"))
        hold.assert_called_once_with(goal)
        self.assertTrue(r.still())
        self.assertEqual(d.fault[0], "recoverable")
        for cmd, args in [
            ("drive", dict(forward_m=-0.3, turn_rad=0)),
            ("look_head", dict(yaw_rad=0.9, pitch_rad=-0.7)),
            ("move_ee", dict(arm="left", pos=[*room.world("center", 0.36, 0.07), 0.83])),
        ]:
            r = self.robot()
            d = self.driver
            d.dispatch("start", dict(command=cmd, args=args))
            for _ in range(120):
                r.step(d.active)
            self.assertFalse(r.still())
            with patch.object(r, "hold", wraps=r.hold) as hold:
                d.watchdog(d.last_rx + 0.5)
            hold.assert_called_once_with(d.goals["1"])
            self.assertTrue(r.still())
            self.assertTrue(d.goals["1"]["confirmed"])
            self.assertEqual(d.fault[0], "fatal")

    def test_body_box_and_speeds(self):
        r = self.robot()
        pose = r.pose.copy()
        goal = {"status": "executing"}
        r.start("drive", (0.1, 0.3))
        for _ in range(1100):
            r.step(goal)
            self.assertLessEqual(abs(r.odom()["lin"]), 0.1 + 1e-9)
            self.assertLessEqual(abs(r.odom()["ang"]), 0.3 + 1e-9)
            if goal["status"] == "succeeded":
                break
        self.assertEqual(goal["status"], "succeeded")
        self.assertAlmostEqual(math.dist(pose[:2], r.pose[:2]), 0.1)
        self.assertAlmostEqual(r.pose[2] - pose[2], 0.3)
        with self.assertRaisesRegex(ValueError, "body safety box"):
            r.start("move_ee", ("left", [0.3, -0.25, 0.9], None))
