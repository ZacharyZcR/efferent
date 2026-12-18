#!/usr/bin/env python3
"""Reference stdio JSONL v1 external robot driver (Python standard library only).

Implements a minimal simulated dual-arm + gripper + mobile-base robot speaking
docs/driver-protocol.md. Used to verify ExtRobot, the generic driver conformance
suite, and the deadman switch without external hardware or pip dependencies.
Optional flags inject a protective stop (recoverable) or an emergency stop
(fatal) after a number of goal polls, and declare the `recover` op.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from typing import Any

PROTOCOL_VERSION = 1
DT_S = 0.01
ARM_LIN_SPEED = 0.05  # m/s
GRIP_DURATION_S = 0.5
BASE_SPEED = 0.25  # m/s or rad/s

HOME_POS = {
    "left": [0.42, 0.15, 0.87],
    "right": [0.42, -0.15, 0.87],
}
REST_QUAT = [0.0, 0.031, 0.0, 0.9995]


def dist3(a: list[float], b: list[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


class FakeArmDriver:
    def __init__(
        self,
        deadman_ms: int,
        brake_ms: int,
        state_file: str | None,
        refuse_cancel: bool,
        missing_goal_after: int | None,
        fault_after: tuple[int, str, str] | None = None,
    ) -> None:
        self.deadman_ms = deadman_ms
        self.brake_s = brake_ms / 1000.0
        self.state_file = state_file
        self.refuse_cancel = refuse_cancel
        self.missing_goal_after = missing_goal_after
        self.goal_polls = 0
        # (goal polls, fault class, message) of a stop to inject once
        self.fault_after = fault_after
        # (fault class, message) of the stop holding the robot, if any
        self.fault: tuple[str, str] | None = None

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.last_rx = time.monotonic()
        self.deadman_tripped = False
        self.stop_reason: str | None = None
        self.stopped_at: float | None = None

        self.arms: dict[str, list[float]] = {k: list(v) for k, v in HOME_POS.items()}
        self.arm_quats: dict[str, list[float]] = {k: list(REST_QUAT) for k in HOME_POS}
        self.arm_motion: dict[str, dict[str, Any] | None] = {"left": None, "right": None}

        self.grip_width: dict[str, float] = {"left": 0.082, "right": 0.082}
        self.grip_motion: dict[str, dict[str, Any] | None] = {"left": None, "right": None}

        self.base_motion: dict[str, Any] | None = None
        self.brake_left_s = 0.0
        self.odom = [0.0, 0.0, 0.0]

        self.objects = [
            {"name": "apple_b01_00", "pos_base": [0.4258, 0.1474, 0.6696]},
            {"name": "tangerine_b01_00", "pos_base": [0.4288, -0.1316, 0.6694]},
        ]

        self.goals: dict[str, dict[str, Any]] = {}
        self.next_goal = 1
        self._write_state_file_locked()

    def _write_state_file_locked(self) -> None:
        if not self.state_file:
            return
        moving = (
            any(m is not None for m in self.arm_motion.values())
            or any(m is not None for m in self.grip_motion.values())
            or self.base_motion is not None
        )
        payload = {
            "moving": moving,
            "deadman_tripped": self.deadman_tripped,
            "stop_reason": self.stop_reason,
            "stopped_at_wall": self.stopped_at,
            "left_pos": [round(v, 5) for v in self.arms["left"]],
            "right_pos": [round(v, 5) for v in self.arms["right"]],
        }
        tmp = f"{self.state_file}.tmp.{os.getpid()}"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        os.replace(tmp, self.state_file)

    def _new_goal_locked(self, kind: str, arm: str | None = None) -> str:
        gid = f"ext-{self.next_goal}"
        self.next_goal += 1
        self.goals[gid] = {
            "kind": kind,
            "arm": arm,
            "status": "executing",
            "message": "",
            "pos_err_mm": None,
            "result": None,
        }
        return gid

    def _halt_all_locked(self, reason: str) -> None:
        for side in ("left", "right"):
            m = self.arm_motion[side]
            if m is not None:
                g = self.goals.get(m["goal"])
                if g and g["status"] in ("accepted", "executing"):
                    g["status"] = "aborted"
                    g["message"] = reason
                self.arm_motion[side] = None
            gm = self.grip_motion[side]
            if gm is not None:
                g = self.goals.get(gm["goal"])
                if g and g["status"] in ("accepted", "executing"):
                    g["status"] = "aborted"
                    g["message"] = reason
                self.grip_motion[side] = None
        if self.base_motion is not None:
            g = self.goals.get(self.base_motion["goal"])
            if g and g["status"] in ("accepted", "executing"):
                g["status"] = "aborted"
                g["message"] = reason
            self.base_motion = None
            self.brake_left_s = self.brake_s
        self.stop_reason = reason
        self.stopped_at = time.time()
        self._write_state_file_locked()

    def _step_locked(self, dt: float) -> None:
        changed = False
        for side in ("left", "right"):
            m = self.arm_motion[side]
            if m is not None:
                m["elapsed"] += dt
                frac = min(1.0, m["elapsed"] / m["duration"]) if m["duration"] > 1e-9 else 1.0
                self.arms[side] = [
                    s + frac * (t - s) for s, t in zip(m["start"], m["target"])
                ]
                err_mm = round(dist3(self.arms[side], m["target"]) * 1000.0, 2)
                g = self.goals[m["goal"]]
                g["pos_err_mm"] = {side: err_mm}
                if frac >= 1.0:
                    self.arm_quats[side] = list(m["quat"])
                    g["status"] = "succeeded"
                    g["message"] = "reached: holding"
                    self.arm_motion[side] = None
                    changed = True

            gm = self.grip_motion[side]
            if gm is not None:
                gm["elapsed"] += dt
                frac = min(1.0, gm["elapsed"] / gm["duration"]) if gm["duration"] > 1e-9 else 1.0
                self.grip_width[side] = gm["from"] + frac * (gm["to"] - gm["from"])
                if frac >= 1.0:
                    measured = round(self.grip_width[side], 4)
                    g = self.goals[gm["goal"]]
                    g["status"] = "succeeded"
                    g["message"] = f"gripper at {measured:.4f} m"
                    g["result"] = {
                        "commanded_m": round(gm["to"], 4),
                        "measured_m": measured,
                        "holding": False,
                    }
                    self.grip_motion[side] = None
                    changed = True

        if self.brake_left_s > 0.0:
            self.brake_left_s = max(0.0, self.brake_left_s - dt)
        elif self.base_motion is not None:
            bm = self.base_motion
            bm["elapsed"] += dt
            if bm["elapsed"] >= bm["duration"]:
                self.odom[2] += bm["turn_rad"]
                self.odom[0] += bm["forward_m"] * math.cos(self.odom[2])
                self.odom[1] += bm["forward_m"] * math.sin(self.odom[2])
                g = self.goals[bm["goal"]]
                g["status"] = "succeeded"
                g["message"] = "arrived"
                g["result"] = {
                    "moved_m": round(abs(bm["forward_m"]), 4),
                    "turned_rad": round(bm["turn_rad"], 4),
                    "odom": [round(v, 4) for v in self.odom],
                }
                self.base_motion = None
                self.brake_left_s = self.brake_s
                changed = True

        if changed:
            self._write_state_file_locked()

    def run_loop(self) -> None:
        last = time.monotonic()
        while not self.stop_event.is_set():
            time.sleep(DT_S)
            now = time.monotonic()
            dt = min(0.05, max(0.0, now - last))
            last = now
            with self.lock:
                if not self.deadman_tripped and (now - self.last_rx) * 1000.0 >= self.deadman_ms:
                    self.deadman_tripped = True
                    self._halt_all_locked("deadman timeout")
                else:
                    self._step_locked(dt)

    def handle(self, req: dict[str, Any]) -> dict[str, Any]:
        req_id = req["id"]
        op = req.get("op")
        with self.lock:
            self.last_rx = time.monotonic()
            if self.deadman_tripped:
                return {"id": req_id, "error": "deadman tripped: restart driver", "fault": "fatal"}

            if op == "alive":
                if self.fault is not None:
                    return {"id": req_id, "error": self.fault[1], "fault": self.fault[0]}
                return {"id": req_id, "ok": True}

            if op == "recover":
                if self.fault is not None and self.fault[0] == "fatal":
                    return {"id": req_id, "error": f"{self.fault[1]}: cannot be cleared remotely", "fault": "fatal"}
                self.fault = None
                return {"id": req_id, "ok": True}

            if op == "start":
                command = req.get("command")
                cargs = req.get("args")
                if not isinstance(cargs, dict):
                    return {"id": req_id, "error": f"start({command}): args must be an object"}
                if self.fault is not None:
                    return {"id": req_id, "error": f"{command}: {self.fault[1]}", "fault": self.fault[0]}

                if command == "move_ee":
                    arm = cargs.get("arm")
                    pos = cargs.get("pos")
                    quat = cargs.get("quat_xyzw")
                    if arm not in ("left", "right") or not isinstance(pos, list) or len(pos) != 3:
                        return {"id": req_id, "error": "move_ee: invalid arm or pos"}
                    if not isinstance(quat, list) or len(quat) != 4:
                        return {"id": req_id, "error": "move_ee: invalid quat_xyzw"}
                    if self.base_motion is not None or self.brake_left_s > 0.0:
                        return {
                            "id": req_id,
                            "error": "move_ee: the base is driving or braking; wait or stop it first",
                        }
                    if self.arm_motion[arm] is not None:
                        old = self.arm_motion[arm]["goal"]
                        self.goals[old]["status"] = "preempted"
                        self.goals[old]["message"] = "preempted by a newer arm goal"
                    start = list(self.arms[arm])
                    target = [float(v) for v in pos]
                    dist = dist3(start, target)
                    duration = max(0.2, dist / ARM_LIN_SPEED)
                    gid = self._new_goal_locked("arm", arm)
                    self.arm_motion[arm] = {
                        "goal": gid,
                        "start": start,
                        "target": target,
                        "quat": [float(v) for v in quat],
                        "duration": duration,
                        "elapsed": 0.0,
                    }
                    self._write_state_file_locked()
                    return {"id": req_id, "goal_id": gid}

                if command == "grip":
                    arm = cargs.get("arm")
                    close = cargs.get("close")
                    if arm not in ("left", "right") or not isinstance(close, bool):
                        return {"id": req_id, "error": "grip: invalid arm or close"}
                    if self.base_motion is not None or self.brake_left_s > 0.0:
                        return {
                            "id": req_id,
                            "error": "grip: the base is driving or braking; wait or stop it first",
                        }
                    if self.grip_motion[arm] is not None:
                        old = self.grip_motion[arm]["goal"]
                        self.goals[old]["status"] = "preempted"
                    gid = self._new_goal_locked("grip", arm)
                    self.grip_motion[arm] = {
                        "goal": gid,
                        "from": self.grip_width[arm],
                        "to": 0.0 if close else 0.082,
                        "duration": GRIP_DURATION_S,
                        "elapsed": 0.0,
                    }
                    self._write_state_file_locked()
                    return {"id": req_id, "goal_id": gid}

                if command == "drive":
                    if "forward_m" not in cargs or "turn_rad" not in cargs:
                        return {"id": req_id, "error": "drive: missing forward_m or turn_rad"}
                    forward_m = float(cargs["forward_m"])
                    turn_rad = float(cargs["turn_rad"])
                    if not (math.isfinite(forward_m) and math.isfinite(turn_rad)):
                        return {"id": req_id, "error": "drive: non-finite argument"}
                    if any(m is not None for m in self.arm_motion.values()) or any(
                        m is not None for m in self.grip_motion.values()
                    ):
                        return {
                            "id": req_id,
                            "error": "drive: an arm or gripper is moving; wait or stop it first",
                        }
                    if self.brake_left_s > 0.0:
                        return {
                            "id": req_id,
                            "error": "drive: the base is braking; wait for it to stop first",
                        }
                    if self.base_motion is not None:
                        old = self.base_motion["goal"]
                        self.goals[old]["status"] = "preempted"
                    duration = max(0.5, (abs(forward_m) + abs(turn_rad)) / BASE_SPEED)
                    gid = self._new_goal_locked("base")
                    self.base_motion = {
                        "goal": gid,
                        "forward_m": forward_m,
                        "turn_rad": turn_rad,
                        "duration": duration,
                        "elapsed": 0.0,
                    }
                    self._write_state_file_locked()
                    return {"id": req_id, "goal_id": gid}

                return {"id": req_id, "error": f"unsupported command: {command}"}

            if op == "goal":
                gid = req.get("goal_id")
                self.goal_polls += 1
                if self.fault_after is not None and self.goal_polls > self.fault_after[0]:
                    self.fault = self.fault_after[1:]
                    self.fault_after = None
                    self._halt_all_locked(self.fault[1])
                if (
                    (
                        self.missing_goal_after is not None
                        and self.goal_polls > self.missing_goal_after
                    )
                    or not isinstance(gid, str)
                    or gid not in self.goals
                ):
                    return {"id": req_id, "error": f"unknown goal {gid}"}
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
                if self.refuse_cancel:
                    return {"id": req_id, "error": f"cancel of {gid} refused"}
                if not isinstance(gid, str) or gid not in self.goals:
                    return {"id": req_id, "error": f"unknown goal {gid}"}
                g = self.goals[gid]
                if g["kind"] == "arm":
                    arm = g["arm"]
                    if self.arm_motion[arm] is not None and self.arm_motion[arm]["goal"] == gid:
                        self.arm_motion[arm] = None
                        g["status"] = "canceled"
                        g["message"] = "canceled: the arm holds where it is"
                elif g["kind"] == "grip":
                    arm = g["arm"]
                    if self.grip_motion[arm] is not None and self.grip_motion[arm]["goal"] == gid:
                        self.grip_motion[arm] = None
                        g["status"] = "canceled"
                        g["message"] = "canceled: gripper holds where it is"
                elif g["kind"] == "base":
                    if self.base_motion is not None and self.base_motion["goal"] == gid:
                        self.base_motion = None
                        self.brake_left_s = self.brake_s
                        g["status"] = "canceled"
                        g["message"] = "canceled: the base brakes"
                self._write_state_file_locked()
                return {"id": req_id, "status": g["status"]}

            if op == "observe":
                what = req.get("what")
                oargs = req.get("args") or {}
                if not isinstance(oargs, dict):
                    return {"id": req_id, "error": f"observe({what}): args must be an object"}
                if what == "find":
                    query = str(oargs.get("query", ""))
                    found = [o for o in self.objects if query in o["name"]]
                    found.sort(key=lambda o: o["pos_base"][0])
                    return {"id": req_id, "data": found}
                if what == "state":
                    return {
                        "id": req_id,
                        "data": {
                            "left": {
                                "pos": [round(v, 5) for v in self.arms["left"]],
                                "quat_xyzw": self.arm_quats["left"],
                            },
                            "right": {
                                "pos": [round(v, 5) for v in self.arms["right"]],
                                "quat_xyzw": self.arm_quats["right"],
                            },
                            "base": {
                                "x": round(self.odom[0], 4),
                                "y": round(self.odom[1], 4),
                                "yaw": round(self.odom[2], 4),
                            },
                        },
                    }
                return {"id": req_id, "error": f"unsupported observation: {what}"}

            return {"id": req_id, "error": f"unsupported op: {op}"}

    def on_eof(self) -> None:
        with self.lock:
            self._halt_all_locked("runtime disconnected (eof)")
        self.stop_event.set()


def emit(obj: dict[str, Any]) -> None:
    sys.stdout.write(json.dumps(obj, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def main() -> int:
    parser = argparse.ArgumentParser(description="Reference stdio JSONL v1 fake-arm driver")
    parser.add_argument("--deadman-ms", type=int, default=500)
    parser.add_argument("--brake-ms", type=int, default=500)
    parser.add_argument("--state-file", type=str, default=None)
    parser.add_argument("--refuse-cancel", action="store_true")
    parser.add_argument("--missing-goal-after", type=int, default=None)
    parser.add_argument("--protective-stop-after", type=int, default=None)
    parser.add_argument("--estop-after", type=int, default=None)
    parser.add_argument("--recover", action="store_true", help="declare the recover op in hello")
    args = parser.parse_args()

    fault_after = None
    if args.protective_stop_after is not None:
        fault_after = (args.protective_stop_after, "recoverable", "protective stop")
    elif args.estop_after is not None:
        fault_after = (args.estop_after, "fatal", "emergency stop")

    driver = FakeArmDriver(
        deadman_ms=args.deadman_ms,
        brake_ms=args.brake_ms,
        state_file=args.state_file,
        refuse_cancel=args.refuse_cancel,
        missing_goal_after=args.missing_goal_after,
        fault_after=fault_after,
    )
    worker = threading.Thread(target=driver.run_loop, daemon=True)
    worker.start()

    emit(
        {
            "op": "hello",
            "version": PROTOCOL_VERSION,
            "driver": "fake-arm",
            "robot": "g1d-fake",
            "deadman_ms": args.deadman_ms,
            "capabilities": {
                "commands": [
                    {"name": "move_ee", "resumable": True},
                    {"name": "grip", "resumable": True, "result_key": "gripper"},
                    {"name": "drive", "resumable": False, "result_key": "base"},
                ],
                "observations": ["state", "find"],
                **({"recover": True} if args.recover else {}),
                "probe": {
                    "start": {
                        "command": "move_ee",
                        "args": {
                            "arm": "left",
                            "pos": [0.40, 0.15, 0.78],
                            "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                        },
                    },
                    "conflict": {
                        "command": "drive",
                        "args": {"forward_m": -0.2, "turn_rad": 0.0},
                    },
                    "independent": {
                        "command": "move_ee",
                        "args": {
                            "arm": "right",
                            "pos": [0.40, -0.15, 0.78],
                            "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                        },
                    },
                    "brakes": args.brake_ms > 0,
                    "hold_pos": "/left/pos",
                },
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
        worker.join(timeout=1.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
