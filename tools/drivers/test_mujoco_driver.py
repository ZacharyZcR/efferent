"""Protocol checks without MuJoCo, OpenGL or a running subprocess."""

import unittest
from unittest.mock import Mock

from tools.drivers import mujoco_driver as mj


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

    def test_image_requires_the_desk_camera(self):
        self.assertEqual(mj.HELLO["capabilities"]["observations"], ["state", "image"])
        for args in ({}, {"camera": "unknown"}, {"camera": "desk", "extra": 0}):
            self.assertIn("error", self.request("observe", what="image", args=args))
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


if __name__ == "__main__":
    unittest.main()
