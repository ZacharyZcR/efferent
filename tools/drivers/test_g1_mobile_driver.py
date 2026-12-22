"""Offline protocol checks and opt-in fixed-step room simulations."""

import base64
import io
import json
import math
import os
import unittest
import xml.etree.ElementTree as ET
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
                set_torso=(True, "torso"),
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
            ("set_torso", dict(height_m=-0.001)),
            ("set_torso", dict(height_m=room.STROKE + 0.001)),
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
        commands = [
            ("drive", dict(forward_m=0.1, turn_rad=0)),
            ("set_torso", dict(height_m=0.35)),
            ("look_head", dict(yaw_rad=0.5, pitch_rad=0)),
            ("move_j", dict(arm="left", q=[0] * 7)),
            ("move_ee", dict(arm="left", pos=[0, 0.2, 0.9])),
            ("grip", dict(arm="right", action="close")),
        ]
        for cmd, args in commands:
            reply = driver.dispatch("start", dict(command=cmd, args=args))
            self.assertIn("goal_id", reply)
            for other, params in commands:
                self.assertIn("error", driver.dispatch("start", dict(command=other, args=params)))
            self.assertEqual(driver.dispatch("cancel", reply)["status"], "canceled")

    def test_cancel_classifies_brake_contact(self):
        for command, args in (
            ("drive", dict(forward_m=0.5, turn_rad=0)),
            ("set_torso", dict(height_m=0)),
        ):
            for hit in (None, "contact with obstacle"):
                with self.subTest(command=command, hit=hit):
                    arm = Mock(command=command, brake_hit=hit)
                    arm.hold.return_value = True
                    d = mobile.Driver(arm)
                    request = d.handle(dict(op="start", command=command, args=args))
                    goal = d.active
                    reply = d.handle(dict(op="cancel", **request))
                    arm.hold.assert_called_once_with(goal)
                    self.assertTrue(reply["confirmed"])
                    if hit:
                        self.assertEqual(reply["status"], "aborted")
                        self.assertEqual(d.handle({"op": "alive"})["fault"], "recoverable")
                    else:
                        self.assertEqual(reply["status"], "canceled")
                        self.assertIsNone(d.fault)

    def test_brake_contact_never_downgrades_fatal_stop(self):
        for confirmed in (False, True):
            with self.subTest(confirmed=confirmed):
                arm = Mock(command="drive", brake_hit="contact with obstacle")
                arm.hold.return_value = confirmed
                d = mobile.Driver(arm)
                request = d.dispatch("start", dict(command="drive", args=dict(forward_m=0.5, turn_rad=0)))
                if confirmed:
                    d.watchdog(d.last_rx + 0.5)
                    self.assertEqual(d.fault, ("fatal", "deadman timeout"))
                else:
                    self.assertEqual(d.dispatch("cancel", request)["fault"], "fatal")
                    self.assertEqual(d.fault, ("fatal", "hold not confirmed"))
                self.assertEqual(d.goals[request["goal_id"]]["confirmed"], confirmed)
                self.assertEqual(d.recover()["fault"], "fatal")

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
        arm.command = "look_head"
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

    def robot(self, index=1, log=None, profile="nominal", station="center"):
        scene = room.load_scene("room:" + list(room.TASKS)[index - 1])
        scene["start"] = room.STATIONS[station]
        self.r = mobile.MobileRobot(self.mj, scene, log, perturb=profile)
        self.driver = mobile.Driver(self.r)
        return self.r

    def goal(self, cmd, **args):
        r = self.r
        r.start(cmd, mobile.parse(cmd, args))
        goal = {"status": "executing"}
        for _ in range(int((r.duration + 1) / r.dt)):
            r.step(goal)
            if cmd == "set_torso":
                self.assertLessEqual(abs(r.lift.qvel[0]), 0.05)
            if goal["status"] != "executing":
                break
        self.assertEqual(goal["status"], "succeeded", (cmd, args, goal))
        self.assertTrue(r.still() if cmd in mobile.LIMITS else r.still(mobile.g1.SETTLED))
        return goal.get("result")

    def move(self, arm, pos):
        self.goal("move_ee", arm=arm, pos=pos)

    def grip(self, arm, action):
        return self.goal("grip", arm=arm, action=action)["holding_id"]

    def test_spawn_yaw_composes_with_target_roll(self):
        r = self.robot()
        r.home = (1, 2, math.pi / 2)
        roll = r.np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
        with patch.object(mobile.g1.G1Robot, "solve") as solve:
            r.solve("left", r.arms["left"]["seed"], [0.3, 0.1, 0.8], roll)
        _, _, pos, rot = solve.call_args.args
        r.np.testing.assert_allclose(pos, [0.9, 2.3, 0.8])
        r.np.testing.assert_allclose(rot, [[0, 0, 1], [1, 0, 0], [0, 1, 0]], atol=1e-12)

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
                    self.assertIsNone(r.collision())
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
                        kinematic_base=False,
                    ),
                )
                self.assertEqual(frames[-1]["t"], r.state()["time_s"])
                self.assertEqual(len(frames[-1]["chassis"]["pos"]), 3)
                self.assertEqual(len(frames[-1]["chassis"]["quat_wxyz"]), 4)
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
        for i in range(1, 7):
            r = self.robot(i)
            for obj in r.scene["objects"]:
                if obj["station"] != "center":
                    continue
                self.assertLess(obj["pos"][2], 0.06)
                start = r.np.array(room.STATIONS["center"][:2])
                for name, station in room.STATIONS.items():
                    if name == "center":
                        continue
                    leg = station[:2] - start
                    delta = obj["pos"][:2] - start
                    closest = leg * r.np.clip(delta @ leg / (leg @ leg), 0, 1)
                    self.assertGreater(
                        math.dist(delta, closest), 0.20 + math.hypot(*obj["size_m"][:2]) / 2
                    )

    def test_wheels_and_lift(self):
        r = self.robot()
        m = r.model
        self.assertEqual(m.joint("base").type[0], self.mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.joint("lift").type[0], self.mj.mjtJoint.mjJNT_SLIDE)
        for name in ("left_wheel", "right_wheel"):
            self.assertEqual(m.joint(name).type[0], self.mj.mjtJoint.mjJNT_HINGE)
            self.assertTrue(m.actuator(name).forcelimited[0])
        self.assertTrue(m.actuator("lift").forcelimited[0])
        self.assertEqual({o["id"] for o in r.state()["furniture"]}, set(room.FURNITURE))
        self.assertEqual(self.goal("drive", forward_m=-0.15, turn_rad=0), r.odom())
        for name in ("left_wheel", "right_wheel"):
            self.assertAlmostEqual(r.data.joint(name).qpos[0] * room.RADIUS, -0.15, delta=0.005)
        self.assertLess(math.hypot(*r.twist[:3]), mobile.g1.STILL)
        self.assertLess(math.hypot(*r.twist[3:]), mobile.g1.STILL)
        self.assertLess(max(map(abs, r.joint_speeds())), mobile.g1.STILL)

    def test_cancel_and_resume_lift(self):
        r = self.robot()
        d = self.driver
        target = dict(height_m=0.6)
        request = d.dispatch("start", dict(command="set_torso", args=target))
        for _ in range(200):
            r.step(d.active)
        self.assertEqual(d.dispatch("cancel", request)["status"], "canceled")
        self.assertTrue(r.still())
        self.assertGreater(r.torso()["height_m"], target["height_m"])
        for _ in range(2):
            result = self.goal("set_torso", **target)
            self.assertEqual(result, r.torso())
            self.assertAlmostEqual(result["height_m"], target["height_m"], delta=0.001)

    def test_contact_during_cancel_braking(self):
        for station, command, args in (
            ("center", "drive", dict(forward_m=0.5, turn_rad=0)),
            ("desk", "set_torso", dict(height_m=0)),
        ):
            with self.subTest(command=command):
                # Locate first contact on this solver, then replay up to the preceding step.
                r = self.robot(station=station)
                start = dict(command=command, args=args)
                self.driver.dispatch("start", start)
                for i in range(8000):
                    r.step(self.driver.active)
                    if self.driver.active["status"] != "executing":
                        break
                self.assertIn("collision reflex", self.driver.active["message"])
                r = self.robot(station=station)
                d = self.driver
                request = d.dispatch("start", start)
                for _ in range(i):
                    r.step(d.active)
                self.assertEqual(d.active["status"], "executing")
                self.assertIsNone(r.collision())
                self.assertIsNone(r.brake_hit)
                reply = d.dispatch("cancel", request)
                self.assertEqual(r.brake_hit, "contact with obstacle")
                self.assertTrue(reply["confirmed"] and r.still())
                self.assertEqual(reply["status"], "aborted")
                self.assertIn("collision reflex", reply["message"])
                self.assertEqual(d.handle({"op": "alive"})["fault"], "recoverable")
                self.assertEqual(d.handle(dict(op="start", **start))["fault"], "recoverable")
                self.assertTrue(d.handle({"op": "recover"})["ok"])

    def test_stalled_drive_aborts(self):
        r = self.robot()
        r.model.actuator_forcerange[r.wheels] = [-1e-6, 1e-6]
        r.start("drive", (-0.1, 0))
        goal = {"status": "executing"}
        while goal["status"] == "executing" and r.data.time < 3:
            r.step(goal)
        self.assertEqual(goal["status"], "aborted")
        self.assertTrue(goal["protective"])
        self.assertEqual(goal["result"], r.odom())

    def test_tilt_is_fatal(self):
        # Spawn with a bank angle. Let the full contact solver and driver run.
        xml = ET.fromstring(room.mjcf(room.load_scene()))
        xml.find(".//body[@name='chassis']").set("euler", "0.11 0 0")
        with patch.object(room, "mjcf", return_value=ET.tostring(xml, encoding="unicode")):
            self.robot()
        d = self.driver
        d.run()
        self.assertEqual(d.fault[0], "fatal")
        self.assertIn("tilt", d.fault[1])

    def test_lowering_onto_desk_stops(self):
        r = self.robot(station="desk")
        d = self.driver
        d.dispatch("start", dict(command="set_torso", args=dict(height_m=0)))
        for _ in range(8000):
            r.step(d.active)
            if d.active["status"] != "executing":
                break
        self.assertEqual(d.active["status"], "aborted")
        self.assertTrue(d.active["protective"])
        self.assertTrue(d.stop("aborted", d.active["message"], "recoverable"))
        self.assertEqual(d.fault[0], "recoverable")
        self.assertTrue(r.still())

    def test_pick_and_replace_every_item(self):
        for i in range(1, 7):
            for j in range(len(list(room.TASKS.values())[i - 1])):
                with self.subTest(scene=i, item=j):
                    station = room.load_scene("room:" + list(room.TASKS)[i - 1])["objects"][j][
                        "station"
                    ]
                    r = self.robot(i, station=station)
                    if i == 5:
                        self.trigger_fault()
                    obj = r.scene["objects"][j]
                    if station == "center":
                        self.goal("set_torso", height_m=0)
                    pos = obj["pos"]
                    arm = "left" if r.body_pos(pos)[1] > 0 else "right"
                    above = [*pos[:2], max(0.92 + float(r.lift.qpos[0]), pos[2] + 0.08)]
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
        self.assertLess(math.dist(self.r.pose[:2], (x, y)), 0.02)

    def test_carry_between_stations(self):
        for i, ident, arm, destination, pos in (
            (4, "glass_cup", "left", "coffee_table", [-0.96, -0.07, 0.732]),
            (1, "can_1", "left", "trash_bin", [0.12, -1.105, 0.715]),
            (1, "book_1", "right", "shelf", [-0.075, 1.16, 0.959]),
        ):
            with self.subTest(item=ident):
                log = io.StringIO() if i == 4 else None
                source = "center" if ident == "can_1" else "desk"
                r = self.robot(i, log, station=source)
                obj = next(o for o in r.scene["objects"] if o["id"] == ident)
                if source == "center":
                    self.goal("set_torso", height_m=0)
                above = [*obj["pos"][:2], 0.92 + float(r.lift.qpos[0])]
                self.move(arm, above)
                self.move(arm, obj["pos"])
                self.assertEqual(self.grip(arm, "close"), ident)
                self.move(arm, above)
                self.move(
                    arm,
                    [
                        *room.world(source, 0.32, 0.18 if arm == "left" else -0.18),
                        1.025 + float(r.lift.qpos[0]),
                    ],
                )
                if source == "center":
                    self.goal("set_torso", height_m=room.STROKE)
                else:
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
                            frame["base_collision"]
                            or frame["static_collision"]
                            or frame["high_release"]
                        )
                        self.assertLess(cup["tilt_deg"], 15)
                        self.assertLessEqual(cup["other_n"], 6)

    def test_drawer_and_storage_targets(self):
        r = self.robot(3, station="desk")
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
                self.robot(2, station=name)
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
            ("set_torso", dict(height_m=0)),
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
        for _ in range(2000):
            r.step(goal)
            self.assertLessEqual(abs(r.odom()["lin"]), 0.1 + 1e-9)
            self.assertLessEqual(abs(r.odom()["ang"]), 0.3 + 1e-9)
            if goal["status"] == "succeeded":
                break
        self.assertEqual(goal["status"], "succeeded")
        self.assertAlmostEqual(math.dist(pose[:2], r.pose[:2]), 0.1, delta=0.02)
        self.assertAlmostEqual(r.pose[2] - pose[2], 0.3, delta=0.02)
        with self.assertRaisesRegex(ValueError, "body safety box"):
            r.start("move_ee", ("left", [0.3, -0.25, 0.9], None))
