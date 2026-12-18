"""Mock RTDE for Python unit tests and the Rust stdio conformance test."""

import io
import json
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

control = Mock(FLAG_UPLOAD_SCRIPT=1)
receive = Mock()
tool = Mock()
dashboard = Mock()
modules = {
    "rtde_control": Mock(RTDEControlInterface=control),
    "rtde_receive": Mock(RTDEReceiveInterface=receive),
    "rtde_io": Mock(RTDEIOInterface=tool),
    "dashboard_client": Mock(DashboardClient=dashboard),
}
with patch.dict(sys.modules, modules):
    from tools.drivers import ur_rtde_driver as ur


def reset_rtde():
    for interface in (control, receive, tool, dashboard):
        interface.reset_mock(return_value=True, side_effect=True)
    arm, rx, output = control.return_value, receive.return_value, tool.return_value
    arm.getAsyncOperationProgress.return_value = 1
    arm.isProgramRunning.return_value = True
    arm.reuploadScript.return_value = True
    rx.getRobotMode.return_value = 7
    rx.getSafetyMode.return_value = 1
    rx.getActualTCPPose.return_value = [-0.4, -0.2, 0.3, 0, 0, 0]
    for read in (rx.getActualTCPSpeed, rx.getActualQd, rx.getActualQ):
        read.return_value = [0.0] * 6
    rx.getTimestamp.side_effect = time.monotonic
    rx.getActualDigitalOutputBits.return_value = 0

    def write(pin, level):
        rx.getActualDigitalOutputBits.return_value = int(level) << (16 + pin)
        return True

    output.setToolDigitalOut.side_effect = write
    return arm, rx, output


class GripperTest(unittest.TestCase):
    def setUp(self):
        self.arm, self.rx, self.output = reset_rtde()
        sdk = patch.dict(sys.modules, modules)
        sdk.start()
        self.addCleanup(sdk.stop)

    def hello(self, *flags):
        with patch.object(sys, "argv", ["driver", *flags]), \
             patch.object(sys, "stdin", io.StringIO()), \
             patch.object(sys, "stdout", io.StringIO()) as stdout:
            ur.main()
        return json.loads(stdout.getvalue())["capabilities"]

    def test_only_loopback_hosts_advertise_simulation(self):
        for host in ("192.0.2.1", "2001:db8::1", "::ffff:127.0.0.1"):
            self.assertNotIn("simulated", self.hello("--host", host))
        for host in ("127.0.0.1", "127.1.2.3", "::1"):
            self.assertIs(self.hello("--host", host)["simulated"], True)

        local = (None, None, None, None, ("127.0.0.1", 0))
        remote = (None, None, None, None, ("192.0.2.1", 0))
        with patch.object(ur.socket, "getaddrinfo", return_value=[local, remote]):
            self.assertNotIn("simulated", self.hello("--host", "mixed.test"))
        with patch.object(ur.socket, "getaddrinfo", return_value=[local]):
            self.assertIs(self.hello("--host", "sim.test")["simulated"], True)
            receive.assert_called_with("127.0.0.1")

    def test_opt_in(self):
        bare = self.hello()
        self.assertEqual(bare["commands"], [
            {"name": "move_ee", "resumable": True},
            {"name": "move_j", "resumable": True},
        ])
        self.driver = ur.UrRtdeDriver("mock", 1000, .15, .5, 2., .3, .8, 3., False, None)
        self.assertIn("unsupported", self.grip()["error"])
        self.assertNotIn("gripper", self.request("observe", what="state")["data"])
        tool.assert_not_called()
        enabled = self.hello("--gripper", "tool-do")
        self.assertEqual(enabled["commands"], bare["commands"] + [
            {"name": "grip", "resumable": False, "result_key": "gripper"},
        ])
        self.assertEqual(enabled["probe"], bare["probe"])
        self.output.setToolDigitalOut.assert_not_called()

    def test_invalid_flags_fail_before_connecting(self):
        for flags in (["--gripper", "tool-do", "--gripper-pin", "2"],
                      ["--gripper-pin", "0"], ["--gripper-invert"]):
            with self.assertRaises(SystemExit), patch.object(sys, "stderr", io.StringIO()):
                self.hello(*flags)
        control.assert_not_called()
        tool.assert_not_called()

    def enable(self, pin=0, invert=False):
        self.driver = ur.UrRtdeDriver("mock", 1000, .15, .5, 2., .3, .8, 3., False, None,
                                      gripper_pin=pin, gripper_invert=invert)

    def request(self, op, **args):
        return self.driver.handle({"id": 1, "op": op, **args})

    def grip(self, action="close"):
        return self.request("start", command="grip", args={"action": action})

    def test_action_and_readback(self):
        self.enable(1, True)
        for args in (None, {}, [], {"action": True}, {"action": "release"},
                     {"action": "open", "arm": "left"}):
            self.assertIn("error", self.request("start", command="grip", args=args))
        for action in ("open", "close"):
            gid = self.grip(action)["goal_id"]
            self.driver.gripper.worker.join(timeout=1)
            self.output.setToolDigitalOut.assert_called_with(1, action == "open")
            self.assertEqual(self.request("goal", goal_id=gid)["status"], "executing")
            goal = self.request("goal", goal_id=gid)
            self.assertEqual(goal["status"], "succeeded")
            self.assertEqual(goal["result"], {"open": action == "open", "holding": None})
            self.assertEqual(self.request("observe", what="state")["data"]["gripper"], goal["result"])

    @patch("threading.Thread.start", return_value=None)
    def test_exclusion_and_cancel_by_id(self, _start):
        self.enable()
        for move, stop in (("move_j", self.arm.stopJ), ("move_ee", self.arm.stopL)):
            args = {"q": [0] * 6} if move == "move_j" else self.driver.compute_probe()["start"]["args"]
            arm_id = self.request("start", command=move, args=args)["goal_id"]
            self.assertIn("error", self.grip())
            self.assertEqual(self.request("cancel", goal_id=arm_id)["status"], "canceled")
            stop.assert_called_once()
            self.rx.getActualQd.assert_called()
            gid = self.grip()["goal_id"]
            self.request("cancel", goal_id=arm_id)
            self.assertIn("error", self.request("start", command=move, args=args))
            self.assertIn("error", self.grip())
            self.assertEqual(self.request("cancel", goal_id=gid)["status"], "canceled")
            self.driver._watchdog_tick_locked()
            stop.assert_called_once()
        self.output.setToolDigitalOut.assert_not_called()

    def test_wrong_output_cannot_confirm_a_grip(self):
        self.enable()
        gid = self.grip()["goal_id"]
        self.driver.gripper.worker.join(timeout=1)
        self.rx.getActualDigitalOutputBits.return_value = 1 << 17
        self.driver._watchdog_tick_locked()
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "executing")
        self.assertIn("error", self.request("cancel", goal_id=gid))
        self.rx.getActualDigitalOutputBits.return_value = 1 << 16
        self.assertEqual(self.request("cancel", goal_id=gid)["status"], "succeeded")
        self.output.setToolDigitalOut.assert_called_once_with(0, True)

    def test_unconfirmed_output_never_reports_hold_or_retries(self):
        self.enable()
        self.rx.getTimestamp.side_effect = None
        self.rx.getTimestamp.return_value = 1.0
        gid = self.grip()["goal_id"]
        self.driver.gripper.worker.join(timeout=1)
        self.driver._watchdog_tick_locked()
        self.assertIn("error", self.request("cancel", goal_id=gid))
        self.driver.active["started_at"] -= 5
        self.driver._watchdog_tick_locked()
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")
        self.assertIn("error", self.request("alive"))
        self.assertIn("error", self.grip())
        self.output.setToolDigitalOut.assert_called_once_with(0, True)

    def test_stalled_write_does_not_block_deadman(self):
        self.enable()
        writing, release = threading.Event(), threading.Event()

        def stall(pin, level):
            writing.set()
            return release.wait(2)

        self.output.setToolDigitalOut.side_effect = stall
        try:
            gid = self.grip()["goal_id"]
            self.assertTrue(writing.wait(0.5))
            self.driver.last_rx -= 2
            with self.driver.lock:
                self.driver._watchdog_tick_locked()
            self.assertTrue(self.driver.gripper.worker.is_alive())
            self.assertEqual(self.driver.goals[gid]["status"], "aborted")
            self.assertIn("error", self.grip())
        finally:
            release.set()
            self.driver.gripper.worker.join(timeout=1)

    def test_rejected_output_locks_out_motion(self):
        self.enable()
        self.output.setToolDigitalOut.side_effect = None
        self.output.setToolDigitalOut.return_value = False
        gid = self.grip()["goal_id"]
        self.driver.gripper.worker.join(timeout=1)
        self.assertEqual(self.request("goal", goal_id=gid)["status"], "aborted")
        self.assertIn("error", self.request("start", command="move_j", args={"q": [0] * 6}))
        self.arm.moveJ.assert_not_called()

    def test_unconfirmed_arm_stop_still_excludes_grip(self):
        self.enable()
        gid = self.request("start", command="move_j", args={"q": [0] * 6})["goal_id"]
        self.rx.getActualQd.return_value = [0.02] * 6
        with patch.object(ur, "STOP_CONFIRM_TIMEOUT_S", 0):
            self.assertIn("error", self.request("cancel", goal_id=gid))
        self.assertIn("error", self.grip())
        self.output.setToolDigitalOut.assert_not_called()

    @patch("threading.Thread.start", return_value=None)
    def test_deadman_and_eof_discard_pending_write(self, _start):
        for eof in (False, True):
            self.enable()
            gid = self.grip()["goal_id"]
            if eof:
                self.driver.on_eof()
            else:
                self.driver.last_rx -= 2
                self.driver._watchdog_tick_locked()
            self.assertEqual(self.driver.goals[gid]["status"], "aborted")
            self.assertIn("deadman", self.request("alive")["error"])
            self.assertIn("deadman", self.grip()["error"])
        self.output.setToolDigitalOut.assert_not_called()


class ClassifyFaultTest(unittest.TestCase):
    def test_ready_controller_has_no_fault(self):
        self.assertIsNone(ur.classify_fault(True, 7, 1))
        self.assertIsNone(ur.classify_fault(True, 7, 2))

    def test_only_a_protective_stop_is_recoverable(self):
        self.assertEqual(ur.classify_fault(True, 7, 3)[0], "recoverable")
        for safety in (4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 99):
            fault = ur.classify_fault(True, 7, safety)
            self.assertEqual(fault[0], "fatal", safety)
            self.assertIn(f"safety_mode={safety}", fault[1])

    def test_emergency_stop_and_fault_are_fatal(self):
        self.assertIn("emergency stop", ur.classify_fault(True, 7, 6)[1])
        self.assertIn("emergency stop", ur.classify_fault(True, 3, 7)[1])
        self.assertIn("safety fault", ur.classify_fault(True, 7, 9)[1])

    def test_power_off_and_lost_link_are_fatal(self):
        self.assertEqual(ur.classify_fault(True, 3, 1), ("fatal", "robot not running (robot_mode=3)"))
        self.assertEqual(ur.classify_fault(False, 7, 3), ("fatal", "RTDE disconnected"))


class FaultTest(unittest.TestCase):
    def setUp(self):
        self.arm, self.rx, _ = reset_rtde()
        sdk = patch.dict(sys.modules, modules)
        sdk.start()
        self.addCleanup(sdk.stop)
        self.dashboard = dashboard.return_value
        self.driver = ur.UrRtdeDriver("mock", 1000, .15, .5, 2., .3, .8, 3., False, None)

        def unlock():
            self.rx.getSafetyMode.return_value = 1
            self.arm.isProgramRunning.return_value = False

        self.dashboard.unlockProtectiveStop.side_effect = unlock

    def request(self, op, **args):
        return self.driver.handle({"id": 1, "op": op, **args})

    def test_alive_tags_each_fault_class(self):
        self.assertEqual(self.request("alive"), {"id": 1, "ok": True})
        self.rx.getSafetyMode.return_value = 3
        self.assertEqual(self.request("alive")["fault"], "recoverable")
        self.rx.getSafetyMode.return_value = 7
        self.assertEqual(self.request("alive")["fault"], "fatal")
        self.rx.getSafetyMode.return_value = 1
        self.rx.isConnected.return_value = False
        self.assertEqual(self.request("alive")["fault"], "fatal")

    def test_a_tripped_deadman_or_gripper_fault_is_fatal(self):
        for latch in ("deadman", "gripper"):
            if latch == "deadman":
                self.driver.deadman_tripped = True
            else:
                self.driver.gripper_fault = "grip: tool output not confirmed. Restart driver"
            for op in ("alive", "recover", "start"):
                reply = self.request(op, command="move_j", args={"q": [0] * 6})
                self.assertEqual(reply["fault"], "fatal", (latch, op))
                self.assertIn("deadman" if latch == "deadman" else "Restart driver", reply["error"])
            self.driver.deadman_tripped = False
        self.dashboard.unlockProtectiveStop.assert_not_called()
        self.arm.moveJ.assert_not_called()

    def test_start_is_refused_while_stopped(self):
        self.rx.getSafetyMode.return_value = 3
        reply = self.request("start", command="move_ee", args={"pos": [0.1, 0.2, 0.3], "quat_xyzw": [0, 1, 0, 0]})
        self.assertEqual(reply["fault"], "recoverable")
        self.assertTrue(reply["error"].startswith("move_ee: protective stop"))
        self.arm.moveL.assert_not_called()

    def test_recover_unlocks_a_protective_stop_and_restarts_the_script(self):
        self.rx.getSafetyMode.return_value = 3
        self.assertEqual(self.request("recover"), {"id": 1, "ok": True})
        self.dashboard.unlockProtectiveStop.assert_called_once()
        self.arm.reuploadScript.assert_called_once()
        self.assertEqual(self.request("alive"), {"id": 1, "ok": True})

    def test_recover_never_unlocks_a_fatal_fault(self):
        for safety in (5, 6, 7, 9):
            self.rx.getSafetyMode.return_value = safety
            reply = self.request("recover")
            self.assertEqual(reply["fault"], "fatal", safety)
            self.assertTrue(reply["error"].startswith("cannot recover remotely"))
        self.rx.getSafetyMode.return_value = 1
        self.rx.getRobotMode.return_value = 3
        self.assertEqual(self.request("recover")["fault"], "fatal")
        self.dashboard.unlockProtectiveStop.assert_not_called()

    def test_an_unreachable_dashboard_or_refused_unlock_keeps_the_fault(self):
        self.rx.getSafetyMode.return_value = 3
        self.dashboard.connect.side_effect = RuntimeError("connection refused")
        reply = self.request("recover")
        self.assertEqual(reply["fault"], "recoverable")
        self.assertIn("connection refused", reply["error"])
        self.dashboard.connect.side_effect = None
        self.dashboard.unlockProtectiveStop.side_effect = RuntimeError("wait 5 seconds")
        reply = self.request("recover")
        self.assertEqual(reply["fault"], "recoverable")
        self.assertIn("wait 5 seconds", reply["error"])
        self.assertEqual(self.request("alive")["fault"], "recoverable")

    def test_recover_with_nothing_to_clear_sends_nothing(self):
        self.assertEqual(self.request("recover"), {"id": 1, "ok": True})
        self.dashboard.unlockProtectiveStop.assert_not_called()


if __name__ == "__main__":
    reset_rtde()
    with patch.dict(sys.modules, modules):
        raise SystemExit(ur.main())
