#!/usr/bin/env python3
"""Universal Robots e-Series / URSim external driver (stdio JSONL v1).

Speaks docs/driver-protocol.md over stdin/stdout using ur_rtde
(RTDEControlInterface + RTDEReceiveInterface, optional RTDEIOInterface).

Install ur_rtde in a virtualenv outside the repository, for example:
    python3 -m venv ~/.local/share/efferent-ur
    ~/.local/share/efferent-ur/bin/pip install ur-rtde

Then run via Efferent:
    efferent run --pack ur --robot ext \\
      --driver-cmd "$HOME/.local/share/efferent-ur/bin/python tools/drivers/ur_rtde_driver.py --host 127.0.0.1"
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import math
import os
import socket
import sys
import threading
import time
from concurrent.futures import Future
from typing import Any

import dashboard_client
import rtde_control
import rtde_receive

PROTOCOL_VERSION = 1
STILL_LIN_MPS = 0.002  # 2 mm/s
STILL_ANG_RPS = 0.01  # 0.01 rad/s
STILL_JOINT_RPS = 0.01  # 0.01 rad/s per joint
MAX_JOINT_RAD = 2.0 * math.pi
STOP_CONFIRM_TIMEOUT_S = 2.0
GRIP_CONFIRM_TIMEOUT_S = 2.0
REACHED_TOL_M = 0.005  # 5 mm
REACHED_TOL_RAD = 0.005  # per joint, for move_j
MIN_EXEC_GRACE_S = 0.08
WATCHDOG_POLL_S = 0.02

# UR RTDE robot_mode / safety_mode constants
ROBOT_MODE_RUNNING = 7
SAFETY_MODES_OK = (1, 2)  # NORMAL, REDUCED
SAFETY_MODE_PROTECTIVE_STOP = 3
SAFETY_MODE_NAMES = {
    3: "protective stop",
    4: "recovery mode",
    5: "safeguard stop",
    6: "system emergency stop",
    7: "robot emergency stop",
    8: "safety violation",
    9: "safety fault",
    10: "validate joint id",
    11: "undefined safety mode",
    12: "automatic mode safeguard stop",
    13: "three-position enabling stop",
}
RECOVER_SETTLE_S = 3.0


def classify_fault(connected: bool, robot_mode: int, safety_mode: int) -> tuple[str, str] | None:
    """None when the controller can take motions; else (fault class, message).

    Only a protective stop is recoverable: the dashboard can unlock it once a
    person approved it. Everything else (emergency stop, safeguard stop,
    violation, fault, recovery mode, power off, lost RTDE link) needs a person
    at the robot and is fatal for this session.
    """
    if not connected:
        return "fatal", "RTDE disconnected"
    if safety_mode == SAFETY_MODE_PROTECTIVE_STOP:
        return "recoverable", "protective stop (safety_mode=3)"
    if safety_mode not in SAFETY_MODES_OK:
        name = SAFETY_MODE_NAMES.get(safety_mode, "unknown safety mode")
        return "fatal", f"{name} (safety_mode={safety_mode})"
    if robot_mode != ROBOT_MODE_RUNNING:
        return "fatal", f"robot not running (robot_mode={robot_mode})"
    return None


def fault_reply(req_id: int, fault: tuple[str, str], prefix: str = "") -> dict[str, Any]:
    return {"id": req_id, "error": f"{prefix}{fault[1]}", "fault": fault[0]}


def quat_xyzw_to_rotvec(q: list[float]) -> list[float]:
    qx, qy, qz, qw = (float(v) for v in q)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("quaternion has zero or non-finite norm")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    if qw < 0.0:
        qx, qy, qz, qw = -qx, -qy, -qz, -qw
    v_norm = math.sqrt(qx * qx + qy * qy + qz * qz)
    if v_norm < 1e-12:
        return [0.0, 0.0, 0.0]
    theta = 2.0 * math.atan2(v_norm, qw)
    scale = theta / v_norm
    return [qx * scale, qy * scale, qz * scale]


def rotvec_to_quat_xyzw(r: list[float]) -> list[float]:
    rx, ry, rz = (float(v) for v in r)
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    half = 0.5 * theta
    s = math.sin(half) / theta
    return [rx * s, ry * s, rz * s, math.cos(half)]


def dist3(a: list[float], b: list[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def tcp_speed_norms(speed: list[float]) -> tuple[float, float]:
    lin = math.sqrt(speed[0] ** 2 + speed[1] ** 2 + speed[2] ** 2)
    ang = math.sqrt(speed[3] ** 2 + speed[4] ** 2 + speed[5] ** 2)
    return lin, ang


class ToolDigitalOutput:
    """A single latched output. Readback cannot measure jaw position or object contact."""

    def __init__(self, host: str, pin: int, invert: bool, receive) -> None:
        import rtde_io

        self.io = rtde_io.RTDEIOInterface(host)
        self.pin = pin
        self.invert = invert
        self.receive = receive
        self.worker = None

    def start(self, action: str) -> Future:
        # Keep the SDK write off the watchdog and never retry an ambiguous output.
        write = Future()

        def send():
            if not write.set_running_or_notify_cancel():
                return
            try:
                level = (action == "close") != self.invert
                if not self.io.isConnected() or not self.io.setToolDigitalOut(self.pin, level):
                    raise RuntimeError("tool output rejected")
                write.set_result(None)
            except Exception as exc:
                write.set_exception(exc)

        self.worker = threading.Thread(target=send, daemon=True)
        try:
            self.worker.start()
        except RuntimeError as exc:
            write.set_exception(exc)
        return write

    def disconnect(self) -> None:
        if self.worker is None or not self.worker.is_alive():
            self.io.disconnect()

    def state(self) -> dict[str, Any]:
        bits = self.receive.getActualDigitalOutputBits()
        level = bool(bits & (1 << (16 + self.pin)))
        return {"open": level == self.invert, "holding": None}


class UrRtdeDriver:
    def __init__(
        self,
        host: str,
        deadman_ms: int,
        speed: float,
        accel: float,
        stop_decel: float,
        joint_speed: float,
        joint_accel: float,
        stop_joint_decel: float,
        disable_remote_check: bool,
        state_file: str | None,
        gripper_pin: int | None = None,
        gripper_invert: bool = False,
    ) -> None:
        self.host = host
        self.deadman_ms = deadman_ms
        self.speed = speed
        self.accel = accel
        self.stop_decel = stop_decel
        self.joint_speed = joint_speed
        self.joint_accel = joint_accel
        self.stop_joint_decel = stop_joint_decel
        self.state_file = state_file

        self.rtde_r = rtde_receive.RTDEReceiveInterface(host)
        flags = rtde_control.RTDEControlInterface.FLAG_UPLOAD_SCRIPT
        if disable_remote_check:
            flags |= rtde_control.RTDEControlInterface.FLAG_DISABLE_REMOTE_CONTROL_CHECK
        self.rtde_c = rtde_control.RTDEControlInterface(host, -1.0, flags)

        self.gripper = None
        self.gripper_fault: str | None = None
        if gripper_pin is not None:
            self.gripper = ToolDigitalOutput(host, gripper_pin, gripper_invert, self.rtde_r)

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.last_rx = time.monotonic()
        self.deadman_tripped = False
        self.stop_reason: str | None = None

        self.active: dict[str, Any] | None = None
        self.goals: dict[str, dict[str, Any]] = {}
        self.next_goal = 1

    def _write_state_file_locked(self, reason: str | None = None) -> None:
        if not self.state_file:
            return
        try:
            pose = list(self.rtde_r.getActualTCPPose())
            spd = list(self.rtde_r.getActualTCPSpeed())
            lin, ang = tcp_speed_norms(spd)
        except Exception:
            pose, lin, ang = [0.0] * 6, -1.0, -1.0
        payload = {
            "moving": self.active is not None,
            "deadman_tripped": self.deadman_tripped,
            "stop_reason": reason or self.stop_reason,
            "timestamp_wall": time.time(),
            "tcp_pos": [round(v, 5) for v in pose[:3]],
            "tcp_lin_speed_mps": round(lin, 5),
            "tcp_ang_speed_rps": round(ang, 5),
        }
        tmp = f"{self.state_file}.tmp.{os.getpid()}"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        os.replace(tmp, self.state_file)

    def _wait_still_locked(self, timeout_s: float) -> tuple[bool, float, float]:
        deadline = time.monotonic() + timeout_s
        lin, ang = float("inf"), float("inf")
        while True:
            spd = list(self.rtde_r.getActualTCPSpeed())
            lin, ang = tcp_speed_norms(spd)
            qd = max(abs(v) for v in self.rtde_r.getActualQd())
            if lin <= STILL_LIN_MPS and ang <= STILL_ANG_RPS and qd <= STILL_JOINT_RPS:
                return True, lin, ang
            if time.monotonic() >= deadline:
                return False, lin, ang
            time.sleep(0.01)

    def _stop_and_confirm_locked(self, reason: str) -> tuple[bool, str]:
        # A joint-space move stops in joint space; anything else (or nothing active) with stopL.
        joint = self.active is not None and self.active["command"] == "move_j"
        name = "stopJ" if joint else "stopL"
        try:
            if joint:
                ok = self.rtde_c.stopJ(self.stop_joint_decel)
            else:
                ok = self.rtde_c.stopL(self.stop_decel)
        except Exception as exc:
            return False, f"{name} failed: {exc}"
        if ok is False:
            return False, f"{name} returned false"
        still, lin, ang = self._wait_still_locked(STOP_CONFIRM_TIMEOUT_S)
        if not still:
            return (
                False,
                f"arm still moving after {name} ({lin * 1000.0:.1f} mm/s, {ang:.3f} rad/s)",
            )
        self.stop_reason = reason
        return True, f"{reason}: {name} confirmed still"

    def _refresh_grip_locked(self, goal: dict[str, Any]) -> None:
        active = self.active
        write = active["write"]
        try:
            err = self._check_controller_locked()
            if err:
                raise RuntimeError(err)
            if time.monotonic() - active["started_at"] >= GRIP_CONFIRM_TIMEOUT_S:
                raise RuntimeError("tool output confirmation timed out")
            if not write.done():
                return
            write.result()  # propagate any SDK failure
            # Require a fresh sample even if the requested bit was already set.
            timestamp = self.rtde_r.getTimestamp()
            if not timestamp > active.setdefault("written_at", timestamp):
                return
            state = self.gripper.state()
            if state["open"] != (active["target"] == "open"):
                return
            goal.update(status="succeeded", result=state, message="tool output confirmed")
        except Exception as exc:
            write.cancel()
            self.gripper_fault = f"grip: {exc}. Restart driver"
            goal.update(status="aborted", message=self.gripper_fault)
        self.active = None
        self._write_state_file_locked()

    def _refresh_active_locked(self) -> None:
        if self.active is None:
            return
        gid = self.active["goal"]
        target = self.active["target"]
        g = self.goals[gid]
        if self.active["command"] == "grip":
            self._refresh_grip_locked(g)
            return
        try:
            pose = list(self.rtde_r.getActualTCPPose())
            q = list(self.rtde_r.getActualQ())
            spd = list(self.rtde_r.getActualTCPSpeed())
            safety = int(self.rtde_r.getSafetyMode())
            robot_mode = int(self.rtde_r.getRobotMode())
            prog = self.rtde_c.getAsyncOperationProgress()
        except Exception as exc:
            g["status"] = "aborted"
            g["message"] = f"RTDE read error: {exc}"
            self.active = None
            return

        # move_j targets joints (pos_err_mm stays null); move_ee targets the TCP position
        if self.active["command"] == "move_j":
            err = max(abs(a - b) for a, b in zip(q, target))
            tol, missed = REACHED_TOL_RAD, f"{err:.4f} rad"
        else:
            err = dist3(pose[:3], target[:3])
            tol, missed = REACHED_TOL_M, f"{err * 1000.0:.1f} mm"
            g["pos_err_mm"] = round(err * 1000.0, 2)

        fault = classify_fault(True, robot_mode, safety)
        if fault is not None:
            g["status"] = "aborted"
            g["message"] = f"controller stopped the arm: {fault[1]}"
            self.active = None
            return

        elapsed = time.monotonic() - self.active["started_at"]
        lin, ang = tcp_speed_norms(spd)
        if prog < 0 and elapsed >= MIN_EXEC_GRACE_S:
            if err <= tol and lin <= STILL_LIN_MPS * 2.5 and ang <= STILL_ANG_RPS * 2.5:
                g["status"] = "succeeded"
                g["message"] = "reached: holding"
                self.active = None
                self._write_state_file_locked()
            elif err > tol and lin <= STILL_LIN_MPS:
                g["status"] = "aborted"
                g["message"] = f"{self.active['command']} ended {missed} from target"
                self.active = None
                self._write_state_file_locked()

    def _check_controller_locked(self) -> tuple[str, str] | None:
        """None when ready; else (fault class, message) as in classify_fault."""
        if self.deadman_tripped:
            return "fatal", "deadman tripped: restart driver"
        if self.gripper_fault:
            return "fatal", self.gripper_fault
        if not self.rtde_r.isConnected() or not self.rtde_c.isConnected():
            return classify_fault(False, 0, 0)
        return classify_fault(True, int(self.rtde_r.getRobotMode()), int(self.rtde_r.getSafetyMode()))

    def _recover_locked(self, req_id: int) -> dict[str, Any]:
        """Unlock a protective stop through the dashboard (port 29999), then
        wait until the controller is ready again. Anything else stays locked."""
        fault = self._check_controller_locked()
        if fault is None:
            return {"id": req_id, "ok": True}
        if fault[0] != "recoverable":
            return fault_reply(req_id, fault, "cannot recover remotely: ")
        try:
            dashboard = dashboard_client.DashboardClient(self.host)
            dashboard.connect()
            try:
                dashboard.unlockProtectiveStop()
            finally:
                dashboard.disconnect()
        except Exception as exc:
            return fault_reply(req_id, fault, f"unlockProtectiveStop failed ({exc}): ")
        deadline = time.monotonic() + RECOVER_SETTLE_S
        while (fault := self._check_controller_locked()) is not None:
            if fault[0] != "recoverable" or time.monotonic() >= deadline:
                return fault_reply(req_id, fault, "still stopped after unlock: ")
            time.sleep(0.05)
        try:
            # a protective stop ends the RTDE control script; it must run again before moveL/moveJ
            if not self.rtde_c.isProgramRunning() and not self.rtde_c.reuploadScript():
                return {"id": req_id, "error": "unlocked, but the RTDE control script did not restart", "fault": "recoverable"}
        except Exception as exc:
            return {"id": req_id, "error": f"unlocked, but the RTDE control script did not restart ({exc})", "fault": "recoverable"}
        self.stop_reason = "recovered from protective stop"
        self._write_state_file_locked()
        return {"id": req_id, "ok": True}

    def run_watchdog(self) -> None:
        while not self.stop_event.is_set():
            time.sleep(WATCHDOG_POLL_S)
            with self.lock:
                self._watchdog_tick_locked()

    def _watchdog_tick_locked(self) -> None:
        if self.deadman_tripped:
            return
        if (time.monotonic() - self.last_rx) * 1000.0 < self.deadman_ms:
            self._refresh_active_locked()
            return
        self._abort_locked("deadman timeout")

    def _abort_locked(self, reason: str) -> None:
        self.deadman_tripped = True
        if self.active is not None and self.active["command"] == "grip":
            self.active["write"].cancel()
        ok, msg = self._stop_and_confirm_locked(reason)
        if self.active is not None:
            goal = self.goals[self.active["goal"]]
            goal.update(status="aborted", message=msg if ok else f"{reason} ({msg})")
            self.active = None
        self._write_state_file_locked(reason)

    def compute_probe(self) -> dict[str, Any] | None:
        """Compute a safe, IK-feasible conformance probe target relative to the current TCP pose."""
        with self.lock:
            if self._check_controller_locked() is not None:
                return None
            pose = list(self.rtde_r.getActualTCPPose())
            quat = rotvec_to_quat_xyzw(pose[3:6])
            offsets = [
                (0.15, 0.0, 0.0),
                (-0.15, 0.0, 0.0),
                (0.0, 0.15, 0.0),
                (0.0, -0.15, 0.0),
                (0.0, 0.0, 0.12),
                (0.0, 0.0, -0.12),
            ]
            for dx, dy, dz in offsets:
                cand = [
                    pose[0] + dx,
                    pose[1] + dy,
                    pose[2] + dz,
                    pose[3],
                    pose[4],
                    pose[5],
                ]
                if self.rtde_c.isPoseWithinSafetyLimits(cand) and self.rtde_c.getInverseKinematicsHasSolution(cand):
                    return {
                        "start": {
                            "command": "move_ee",
                            "args": {
                                "pos": [round(v, 5) for v in cand[:3]],
                                "quat_xyzw": [round(v, 5) for v in quat],
                            },
                        },
                        "conflict": None,
                        "independent": None,
                        "brakes": False,
                        "hold_pos": "/tcp/pos",
                    }
            return None

    def _ee_target_locked(self, cargs: dict[str, Any]) -> tuple[list[float], str | None]:
        """The checked TCP pose [x, y, z, rx, ry, rz] for move_ee, or an error."""
        pos = cargs.get("pos")
        quat = cargs.get("quat_xyzw")
        if (
            not isinstance(pos, list)
            or len(pos) != 3
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pos)
        ):
            return [], "invalid pos"
        if not isinstance(quat, list) or len(quat) != 4:
            return [], "invalid quat_xyzw"
        try:
            rotvec = quat_xyzw_to_rotvec(quat)
        except ValueError as exc:
            return [], str(exc)
        target = [float(pos[0]), float(pos[1]), float(pos[2]), *rotvec]
        if not self.rtde_c.isPoseWithinSafetyLimits(target):
            return [], "target outside UR safety limits"
        if not self.rtde_c.getInverseKinematicsHasSolution(target):
            return [], "no IK solution for target pose"
        return target, None

    def _joint_target_locked(self, cargs: dict[str, Any]) -> tuple[list[float], str | None]:
        """The checked joint target q for move_j, or an error."""
        q = cargs.get("q")
        if (
            not isinstance(q, list)
            or len(q) != 6
            or not all(isinstance(v, (int, float)) and math.isfinite(v) and abs(v) <= MAX_JOINT_RAD for v in q)
        ):
            return [], "invalid q (six finite angles within one turn)"
        q = [float(v) for v in q]
        if not self.rtde_c.isJointsWithinSafetyLimits(q):
            return [], "target outside UR joint safety limits"
        return q, None

    def _start_locked(self, req_id: int, command: str, target: list[float] | str) -> dict[str, Any]:
        if self.active is not None:
            if command == "grip" or self.active["command"] == "grip":
                return {"id": req_id, "error": "arm or gripper busy"}
            old_id = self.active["goal"]
            self.goals[old_id]["status"] = "preempted"
            self.goals[old_id]["message"] = f"preempted by a newer {command} goal"
            self.active = None

        if command != "grip":
            if command == "move_ee":
                ok = self.rtde_c.moveL(target, self.speed, self.accel, True)
            else:
                ok = self.rtde_c.moveJ(target, self.joint_speed, self.joint_accel, True)
            if not ok:
                return {"id": req_id, "error": f"{command}: RTDE rejected the command"}

        gid = f"ur-{self.next_goal}"
        self.next_goal += 1
        self.goals[gid] = {
            "status": "executing",
            "message": "",
            "pos_err_mm": None,
            "result": None,
        }
        self.active = {
            "goal": gid,
            "command": command,
            "target": target,
            "started_at": time.monotonic(),
        }
        if command == "grip":
            self.active["write"] = self.gripper.start(target)
        self._write_state_file_locked()
        return {"id": req_id, "goal_id": gid}

    def handle(self, req: dict[str, Any]) -> dict[str, Any]:
        req_id = req["id"]
        op = req.get("op")
        with self.lock:
            self.last_rx = time.monotonic()

            if op == "alive":
                fault = self._check_controller_locked()
                if fault:
                    return fault_reply(req_id, fault)
                return {"id": req_id, "ok": True}

            if self.deadman_tripped:
                return {"id": req_id, "error": "deadman tripped: restart driver", "fault": "fatal"}

            if op == "recover":
                return self._recover_locked(req_id)

            if op == "observe":
                what = req.get("what")
                if what == "state":
                    fault = self._check_controller_locked()
                    if fault:
                        return fault_reply(req_id, fault)
                    pose = list(self.rtde_r.getActualTCPPose())
                    spd = list(self.rtde_r.getActualTCPSpeed())
                    q = list(self.rtde_r.getActualQ())
                    quat = rotvec_to_quat_xyzw(pose[3:6])
                    tcp_state = {
                        "pos": [round(v, 5) for v in pose[:3]],
                        "quat_xyzw": [round(v, 5) for v in quat],
                        "rotvec": [round(v, 5) for v in pose[3:6]],
                    }
                    data = {
                        "tcp": tcp_state,
                        "tcp_speed": [round(v, 5) for v in spd],
                        "q": [round(v, 5) for v in q],
                        "robot_mode": int(self.rtde_r.getRobotMode()),
                        "safety_mode": int(self.rtde_r.getSafetyMode()),
                    }
                    if self.gripper:
                        try:
                            data["gripper"] = self.gripper.state()
                        except Exception as exc:
                            return {"id": req_id, "error": f"grip readback: {exc}"}
                    return {"id": req_id, "data": data}
                return {"id": req_id, "error": f"unsupported observation: {what}"}

            if op == "start":
                command = req.get("command")
                cargs = req.get("args")
                if command not in ("move_ee", "move_j") and not (command == "grip" and self.gripper):
                    return {"id": req_id, "error": f"unsupported command: {command}"}
                if not isinstance(cargs, dict):
                    return {"id": req_id, "error": f"{command}: args must be an object"}
                fault = self._check_controller_locked()
                if fault:
                    return fault_reply(req_id, fault, f"{command}: ")
                if command == "grip":
                    if set(cargs) != {"action"} or cargs["action"] not in ("open", "close"):
                        return {"id": req_id, "error": "grip: expected only action (open or close)"}
                    return self._start_locked(req_id, command, cargs["action"])
                if command == "move_ee":
                    target, err = self._ee_target_locked(cargs)
                else:
                    target, err = self._joint_target_locked(cargs)
                if err:
                    return {"id": req_id, "error": f"{command}: {err}"}
                return self._start_locked(req_id, command, target)

            if op == "goal":
                gid = req.get("goal_id")
                if not isinstance(gid, str) or gid not in self.goals:
                    return {"id": req_id, "error": f"unknown goal {gid}"}
                self._refresh_active_locked()
                g = self.goals[gid]
                return {
                    "id": req_id,
                    "status": g["status"],
                    "message": g["message"],
                    "pos_err_mm": g["pos_err_mm"],
                    "result": g["result"],
                }

            if op == "cancel":
                gid = req.get("goal_id")
                if not isinstance(gid, str) or gid not in self.goals:
                    return {"id": req_id, "error": f"unknown goal {gid}"}
                self._refresh_active_locked()
                g = self.goals[gid]
                if self.gripper_fault:
                    return {"id": req_id, "error": self.gripper_fault, "fault": "fatal"}
                if self.active is not None and self.active["goal"] == gid:
                    if self.active["command"] == "grip":
                        if not self.active["write"].cancel():
                            return {"id": req_id, "error": "tool output not confirmed"}
                        msg = "canceled before tool output write"
                    else:
                        ok, msg = self._stop_and_confirm_locked("canceled")
                        if not ok:
                            return {"id": req_id, "error": msg}
                    g["status"] = "canceled"
                    g["message"] = msg
                    self.active = None
                    self._write_state_file_locked("canceled")
                return {"id": req_id, "status": g["status"]}

            return {"id": req_id, "error": f"unsupported op: {op}"}

    def on_eof(self) -> None:
        with self.lock:
            self._abort_locked("runtime disconnected (eof)")
        self.stop_event.set()
        try:
            self.rtde_c.disconnect()
            self.rtde_r.disconnect()
            if self.gripper:
                self.gripper.disconnect()
        except Exception:
            pass


def emit(obj: dict[str, Any]) -> None:
    sys.stdout.write(json.dumps(obj, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def loopback_address(host: str) -> str | None:
    """Pin the SDK to a checked address only when every answer is loopback."""
    answers = socket.getaddrinfo(host, None, type=socket.SOCK_STREAM)
    addresses = [ipaddress.ip_address(answer[4][0]) for answer in answers]
    if not addresses or not all(addr.is_loopback if addr.version == 4 else str(addr) == "::1" for addr in addresses):
        return None
    # Prefer IPv4 for dual-stack localhost, matching the URSim port bindings.
    return str(min(addresses, key=lambda addr: addr.version))


def main() -> int:
    parser = argparse.ArgumentParser(description="UR e-Series / URSim stdio JSONL v1 driver")
    parser.add_argument("--host", default="127.0.0.1", help="UR controller or URSim IP/host")
    parser.add_argument("--deadman-ms", type=int, default=1000, help="Deadman timeout [ms]")
    parser.add_argument("--speed", type=float, default=0.15, help="moveL linear speed [m/s]")
    parser.add_argument("--accel", type=float, default=0.5, help="moveL linear accel [m/s^2]")
    parser.add_argument("--stop-decel", type=float, default=2.0, help="stopL decel [m/s^2]")
    parser.add_argument("--joint-speed", type=float, default=0.3, help="moveJ joint speed [rad/s]")
    parser.add_argument("--joint-accel", type=float, default=0.8, help="moveJ joint accel [rad/s^2]")
    parser.add_argument("--stop-joint-decel", type=float, default=3.0, help="stopJ decel [rad/s^2]")
    parser.add_argument(
        "--disable-remote-check",
        action="store_true",
        help="Allow Local control mode (convenient for URSim; use Remote Control on real robots)",
    )
    parser.add_argument("--state-file", type=str, default=None, help="Optional status JSON path")
    parser.add_argument("--gripper", choices=("none", "tool-do"), default="none")
    parser.add_argument("--gripper-pin", type=int, choices=(0, 1), help="Tool DO pin (default 0)")
    parser.add_argument("--gripper-invert", action="store_true", help="Use a low output for close")
    args = parser.parse_args()
    if args.gripper == "none" and (args.gripper_pin is not None or args.gripper_invert):
        parser.error("--gripper-pin and --gripper-invert require --gripper tool-do")

    loopback = loopback_address(args.host)
    driver = UrRtdeDriver(
        host=loopback or args.host,
        deadman_ms=args.deadman_ms,
        speed=args.speed,
        accel=args.accel,
        stop_decel=args.stop_decel,
        joint_speed=args.joint_speed,
        joint_accel=args.joint_accel,
        stop_joint_decel=args.stop_joint_decel,
        disable_remote_check=args.disable_remote_check,
        state_file=args.state_file,
        gripper_pin=(args.gripper_pin or 0) if args.gripper == "tool-do" else None,
        gripper_invert=args.gripper_invert,
    )
    watchdog = threading.Thread(target=driver.run_watchdog, daemon=True)
    watchdog.start()

    commands = [
        {"name": "move_ee", "resumable": True},
        {"name": "move_j", "resumable": True},
    ]
    if driver.gripper:
        commands.append({"name": "grip", "resumable": False, "result_key": "gripper"})
    emit(
        {
            "op": "hello",
            "version": PROTOCOL_VERSION,
            "driver": "ur-rtde",
            "robot": "ur-e-series",
            "deadman_ms": args.deadman_ms,
            "capabilities": {
                "commands": commands,
                "observations": ["state"],
                "recover": True,
                **({"simulated": True} if loopback else {}),
                "probe": driver.compute_probe(),
            },
        }
    )

    try:
        for line in sys.stdin:
            try:
                req = json.loads(line)
            except json.JSONDecodeError:
                emit({"error": "invalid json"})
                continue
            if not isinstance(req, dict) or not isinstance(req.get("id"), int):
                emit({"error": "invalid request: missing integer id"})
                continue
            emit(driver.handle(req))
    finally:
        driver.on_eof()
        watchdog.join(timeout=2.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
