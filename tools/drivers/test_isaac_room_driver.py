"""Room protocol, scene, open-source asset cache, and arm/chassis checks without Kit or a GPU."""

import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

from tools.drivers import isaac_room_assets as room_assets, isaac_room_driver as driver


def _make_minimal_glb(verts, faces):
    """Build a valid minimal GLB v2 buffer for offline loader tests."""
    pos_bytes = struct.pack(f"<{len(verts) * 3}f", *[c for v in verts for c in v])
    idx_bytes = struct.pack(f"<{len(faces) * 3}H", *[i for f in faces for i in f])
    while len(idx_bytes) % 4:
        idx_bytes += b"\x00"
    bin_blob = pos_bytes + idx_bytes
    lo = [min(v[i] for v in verts) for i in range(3)]
    hi = [max(v[i] for v in verts) for i in range(3)]
    gltf = {
        "asset": {"version": "2.0"},
        "meshes": [
            {"primitives": [{"attributes": {"POSITION": 0}, "indices": 1, "mode": 4}]}
        ],
        "accessors": [
            {
                "bufferView": 0,
                "componentType": 5126,
                "count": len(verts),
                "type": "VEC3",
                "min": lo,
                "max": hi,
            },
            {
                "bufferView": 1,
                "componentType": 5123,
                "count": len(faces) * 3,
                "type": "SCALAR",
            },
        ],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": len(pos_bytes)},
            {"buffer": 0, "byteOffset": len(pos_bytes), "byteLength": len(idx_bytes)},
        ],
        "buffers": [{"byteLength": len(bin_blob)}],
    }
    json_blob = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_blob) % 4:
        json_blob += b" "
    total = 12 + 8 + len(json_blob) + 8 + len(bin_blob)
    header = struct.pack("<III", 0x46546C67, 2, total)
    jchunk = struct.pack("<II", len(json_blob), 0x4E4F534A) + json_blob
    bchunk = struct.pack("<II", len(bin_blob), 0x004E4942) + bin_blob
    return header + jchunk + bchunk


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.backend = Mock()
        self.backend.visual_assets = "pbr_mesh_cache"
        self.backend.arm.hello.side_effect = lambda hello: hello
        self.backend.hold.return_value = True
        self.driver = driver.Driver(self.backend, clock=lambda: self.now)
        self.probe = self.driver.hello["capabilities"]["probe"]

    def call(self, op, **fields):
        return self.driver.request(dict(id=1, op=op, **fields))

    def test_contract_and_conflicts(self):
        self.assertEqual(self.driver.hello["capabilities"], driver.mobile.HELLO["capabilities"])
        self.assertEqual(self.driver.hello["deadman_ms"], 500)
        self.assertEqual(self.driver.hello["visual_assets"], "pbr_mesh_cache")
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
            ("move_ee", dict(arm="left", pos=[0.3, 0.1, 0.9], stop_on_contact_n=0.0)),
            ("move_ee", dict(arm="left", pos=[0.3, 0.1, 0.9], stop_on_contact_n=35.0)),
            ("grip", dict(arm="left", action="close", width_m=-0.01)),
            ("grip", dict(arm="left", action="close", width_m=0.09)),
            ("grip", dict(arm="left", action="close", max_force_n=0.0)),
            ("grip", dict(arm="left", action="close", max_force_n=41.0)),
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
        backend.check_arm_reflexes = Mock(return_value=None)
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
        backend.check_arm_reflexes = Mock(return_value=None)
        backend.hold = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "hold"):
            backend.advance()
        arm.on_hold.assert_not_called()

    def test_force_control_contact_stop_and_grip_setpoint_clamp(self):
        self.assertIs(self.driver.hello["capabilities"]["force_control"], True)
        # 1. stop_on_contact_n triggers standard hold() and reports peak contact_n during hold.
        backend = object.__new__(driver.RoomBackend)
        backend.arm = arm = Mock(
            command="move_ee",
            active_arm="left",
            inject=False,
            duration=2.0,
            stop_on_contact_n=2.0,
            _contact_peak_n=0.0,
            _track_contact_arm=None,
        )
        arm.track.return_value = 0.2
        arm.hand_contact_force.return_value = 2.6
        arm.feedback.side_effect = lambda g: g.update(pos_err_mm=8.0)
        backend.step = Mock()
        backend.hit = None
        backend.check_arm_reflexes = Mock(return_value=None)
        def _fake_hold(completed=False):
            arm._contact_peak_n = max(arm._contact_peak_n, 3.1)
            return True
        backend.hold = Mock(side_effect=_fake_hold)
        out = backend.advance()
        backend.hold.assert_called_once_with(completed=False)
        arm.on_hold.assert_called_once_with()
        self.assertEqual(out["status"], "succeeded")
        self.assertEqual(out["result"], {"stopped_on_contact": True, "contact_n": 3.1})

        # Normal move_ee arrival also returns stopped_on_contact=False and contact_n.
        arm.command = "move_ee"
        arm.stop_on_contact_n = None
        arm.track.return_value = 2.0
        arm.hand_contact_force.return_value = 0.0
        backend.hold = Mock(return_value=True)
        out_norm = backend.advance()
        self.assertEqual(out_norm["status"], "succeeded")
        self.assertEqual(out_norm["result"], {"stopped_on_contact": False, "contact_n": 0.0})

        # Unconfirmed hold raises RuntimeError.
        arm.command = "move_ee"
        arm.stop_on_contact_n = 2.0
        arm.track.return_value = 0.2
        arm.hand_contact_force.return_value = 2.6
        backend.hold = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "hold"):
            backend.advance()

        # 2. Planner setpoint clamping enforces ctrl >= q - max_force_n / (2 * FINGER_STIFFNESS).
        planner = object.__new__(driver.Planner)
        planner.command = "grip"
        planner.active_arm = "left"
        planner.origin = 0.04
        planner.target = 0.0
        planner.duration = 0.8
        planner.grip_max_force_n = 2.0
        planner.arms = {"left": {"fqadr": [0, 1], "gact": 0}}
        planner.data = SimpleNamespace(qpos=_Vec([0.022, 0.022]), ctrl=_Vec([0.04]))
        planner._setpoint(0.8)
        self.assertAlmostEqual(planner.data.ctrl[0], 0.022 - 2.0 / (2.0 * driver.FINGER_STIFFNESS))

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
        # Guarded move_ee must not exempt hand contact with static furniture.
        r.stop_on_contact_n = 1.0
        self.assertEqual(backend.collision([(2, 6)]), "contact with obstacle")
        self.assertTrue(r.static_collision)


class ReflexAndSafetyTest(unittest.TestCase):
    def _make_backend(self, command="move_ee"):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy not installed in site-free python")
        backend = object.__new__(driver.RoomBackend)
        backend.np = np
        backend.arm = SimpleNamespace(command=command)
        backend.arm_tau_max = np.array(list(driver.mobile.g1.TAU_MAX) * 2, dtype=float)
        backend.arm_tau = np.zeros(14, dtype=float)
        backend.arm_tracking_err = np.zeros(14, dtype=float)
        backend.torque_over_steps = np.zeros(14, dtype=int)
        return backend

    def test_torque_reflex_requires_sustained_saturation(self):
        backend = self._make_backend("move_ee")
        backend.arm_tau[12] = 4.95
        for _ in range(driver.TORQUE_REFLEX_STEPS - 1):
            self.assertIsNone(backend.check_arm_reflexes())
        msg = backend.check_arm_reflexes()
        self.assertIsNotNone(msg)
        self.assertIn("torque reflex", msg)
        self.assertIn("right joint 6", msg)

    def test_tracking_lag_reflex_triggers_during_arm_motion(self):
        backend = self._make_backend("move_ee")
        backend.arm_tracking_err[3] = driver.ARM_LAG_RAD + 0.005
        msg = backend.check_arm_reflexes()
        self.assertIsNotNone(msg)
        self.assertIn("blocked: left joint 4 lags", msg)

    def test_tracking_lag_ignored_during_grip(self):
        backend = self._make_backend("grip")
        backend.arm_tracking_err[3] = driver.ARM_LAG_RAD + 0.05
        self.assertIsNone(backend.check_arm_reflexes())

    def test_chassis_tilt_over_5_deg_raises_fatal_runtime_error(self):
        backend = object.__new__(driver.RoomBackend)
        backend.tilt_cos_min = math.cos(math.radians(driver.CHASSIS_TILT_MAX_DEG))
        xmat = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, math.cos(math.radians(4.0))]
        backend.arm = SimpleNamespace(chassis=SimpleNamespace(xmat=xmat))
        backend.check_chassis_tilt()
        xmat[8] = math.cos(math.radians(5.5))
        with self.assertRaisesRegex(RuntimeError, "tilt"):
            backend.check_chassis_tilt()

    def test_hold_still_tolerance_and_lift_speed_ceiling(self):
        self.assertEqual(driver.HOLD_STILL_TOL, 1e-3)
        self.assertEqual(driver.HOLD_CONFIRM_STEPS, 5)
        self.assertEqual(driver.HOLD_SOLVER_VEL_MAX, 1e-2)
        self.assertLessEqual(driver.LIFT_MAX_SPEED, 0.05)


class _Vec(list):
    """Minimal pure-Python vector supporting numpy-like indexing for site-free hold tests."""

    def copy(self):
        return _Vec(self)

    def fill(self, value):
        for i in range(len(self)):
            self[i] = value

    def max(self):
        return max(self)

    def mean(self):
        return sum(self) / len(self)

    def __abs__(self):
        return _Vec(abs(v) for v in self)

    def __add__(self, other):
        if isinstance(other, (list, tuple)):
            return _Vec(a + b for a, b in zip(self, other))
        return _Vec(a + other for a in self)

    def __radd__(self, other):
        return self.__add__(other)

    def __sub__(self, other):
        if isinstance(other, (list, tuple)):
            return _Vec(a - b for a, b in zip(self, other))
        return _Vec(a - other for a in self)

    def __mul__(self, other):
        if isinstance(other, (list, tuple)):
            return _Vec(a * b for a, b in zip(self, other))
        return _Vec(a * other for a in self)

    def __rmul__(self, other):
        return self.__mul__(other)

    def __truediv__(self, other):
        if isinstance(other, (list, tuple)):
            return _Vec(a / b for a, b in zip(self, other))
        return _Vec(a / other for a in self)

    def __getitem__(self, key):
        if isinstance(key, list):
            return _Vec(super(_Vec, self).__getitem__(i) for i in key)
        if isinstance(key, slice):
            return _Vec(super(_Vec, self).__getitem__(key))
        return super().__getitem__(key)

    def __setitem__(self, key, value):
        if isinstance(key, list):
            vals = [value] * len(key) if isinstance(value, (int, float)) else list(value)
            for i, v in zip(key, vals):
                super().__setitem__(i, v)
        else:
            super().__setitem__(key, value)


class HoldConfirmationTest(unittest.TestCase):
    def _make_hold_backend(self, step_fn, *, holding=True):
        # Layout: 14 arm DOFs (0..13), 4 fingers (14..17), 2 wheels (18..19), 1 lift (20), 2 head (21..22)
        n_dofs = 23
        qpos = _Vec([0.0] * n_dofs)
        qvel = _Vec([0.0] * n_dofs)
        # Controls: 14 arms (0..13), 2 grippers (14..15), 2 wheels (16..17), 1 lift (18), 2 head (19..20)
        ctrl = _Vec([0.0] * 21)
        site_xpos = [[0.3, 0.18, 0.9], [0.3, -0.18, 0.9]]
        data = SimpleNamespace(qpos=qpos, qvel=qvel, ctrl=ctrl, site_xpos=site_xpos)
        arm = SimpleNamespace(
            data=data,
            all_arm_qadr=list(range(14)),
            all_arm_dadr=list(range(14)),
            all_arm_act=list(range(14)),
            all_arm_lead=_Vec([0.05] * 14),
            all_arm_qdd_stop=_Vec([2.0] * 14),
            robot_qadr=list(range(n_dofs)),
            robot_dadr=list(range(n_dofs)),
            wheels=[16, 17],
            lift_ctrl=18,
            lift=SimpleNamespace(qpos=_Vec([0.0])),
            lifting=False,
            driving=False,
            looking=False,
            command=None,
            active_arm=None,
            target=0.0,
            head_q=[21, 22],
            head_v=[21, 22],
            head_act=[19, 20],
            arms={
                "left": {"site": 0, "fqadr": [14, 15], "gact": 14, "orient": None},
                "right": {"site": 1, "fqadr": [16, 17], "gact": 15, "orient": None},
            },
            measure_grip=lambda side: {"holding": holding and side == "right"},
            tool=lambda side: side,
        )
        backend = object.__new__(driver.RoomBackend)
        backend.arm = arm
        backend.base_q = _Vec([0.0, 0.0, 0.075, 1.0, 0.0, 0.0, 0.0])
        backend.base_v = _Vec([0.0] * 6)
        backend.wheel_q = [18, 19]
        backend.wheel_v = [18, 19]
        backend.wheel_hold_q = _Vec([0.0, 0.0])
        backend.wheel_braked = True
        backend._set_wheel_brake = Mock()
        backend.arm_target_q = _Vec([0.0] * 14)
        backend.torque_over_steps = _Vec([0] * 14)
        backend.hit = None
        backend.step_count = 0

        def _step():
            backend.step_count += 1
            step_fn(backend, backend.step_count)

        backend.step = _step
        return backend

    def test_quat_angle_precision_and_double_cover(self):
        q0 = (1.0, 0.0, 0.0, 0.0)
        theta = 5e-6
        q_small = (math.cos(theta / 2.0), 0.0, 0.0, math.sin(theta / 2.0))
        self.assertAlmostEqual(driver._quat_angle(q0, q_small), theta, places=12)
        self.assertAlmostEqual(driver._quat_angle(q0, (-1.0, 0.0, 0.0, 0.0)), 0.0, places=12)
        q_half_turn = (0.0, 0.0, 0.0, 1.0)
        self.assertAlmostEqual(driver._quat_angle(q0, q_half_turn), math.pi, places=12)

    def test_hold_confirms_with_ghost_solver_vel_and_freezes_ctrl_across_window(self):
        ctrl_trace = []
        target_trace = []

        def step_fn(backend, step_idx):
            # Simulate PhysX PGS closed-contact ghost velocity (> 1e-3, < 1e-2) while truly at rest.
            backend.arm.data.qvel[10] = 0.00125
            backend.arm.data.qvel[16] = -0.00130
            ctrl_trace.append(list(backend.arm.data.ctrl))
            target_trace.append(list(backend.arm_target_q))

        backend = self._make_hold_backend(step_fn, holding=True)
        # Start with a slight arm motion so braking + latch occur before the 5-step quiet window.
        backend.arm.data.qvel[10] = 0.02
        backend.arm.data.qpos[10] = 0.1
        self.assertTrue(backend.hold(completed=True))
        # At least brake + latch + 5 strictly frozen confirmation steps.
        self.assertGreaterEqual(len(ctrl_trace), driver.HOLD_CONFIRM_STEPS + 2)
        win_ctrl = ctrl_trace[-driver.HOLD_CONFIRM_STEPS :]
        win_target = target_trace[-driver.HOLD_CONFIRM_STEPS :]
        for c_row, t_row in zip(win_ctrl, win_target):
            self.assertEqual(c_row, win_ctrl[0])
            self.assertEqual(t_row, win_target[0])
        # Also verify the step immediately preceding the 5-step window set the frozen values
        # (latch step did not count as one of the 5 frozen confirmation steps).
        self.assertEqual(ctrl_trace[-driver.HOLD_CONFIRM_STEPS - 1], win_ctrl[0])
        self.assertEqual(target_trace[-driver.HOLD_CONFIRM_STEPS - 1], win_target[0])

    def test_hold_rejects_real_slow_creep_per_step_and_across_window(self):
        drift_step = 1.05 * driver.DT * driver.HOLD_STILL_TOL

        # 1. Joint slow creep (solver qvel artificially zero, position truly creeping).
        b_joint = self._make_hold_backend(
            lambda b, _: b.arm.data.qpos.__setitem__(16, b.arm.data.qpos[16] + drift_step)
        )
        self.assertFalse(b_joint.hold(completed=True))

        # 2. Chassis linear drift.
        b_lin = self._make_hold_backend(
            lambda b, _: b.base_q.__setitem__(0, b.base_q[0] + drift_step)
        )
        self.assertFalse(b_lin.hold(completed=True))

        # 3. Chassis yaw drift.
        def step_yaw(b, k):
            yaw = k * drift_step
            b.base_q[3:7] = [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]

        b_yaw = self._make_hold_backend(step_yaw)
        self.assertFalse(b_yaw.hold(completed=True))

        # 4. TCP drift.
        def step_tcp(b, _):
            b.arm.data.site_xpos[1][2] += drift_step

        b_tcp = self._make_hold_backend(step_tcp)
        self.assertFalse(b_tcp.hold(completed=True))

        # 5. Whole-window gate: each step below per-step limit, but 5-step span exceeds 5*DT*tol.
        sub_step = 0.8 * driver.DT * driver.HOLD_STILL_TOL
        extra_between = 0.3 * driver.DT * driver.HOLD_STILL_TOL

        def step_with_interstep_drift(b, _):
            b.arm.data.qpos[10] += sub_step

        b_win = self._make_hold_backend(step_with_interstep_drift)
        orig_snap = b_win._hold_snapshot
        calls = [0]

        def drifting_snap():
            calls[0] += 1
            # Add extra drift right before taking `before` (odd calls after latch) so per-step
            # displacement (before->after) stays 0.8*DT*tol while 5-step window accumulates 1.1*5*DT*tol.
            if calls[0] % 2 == 1 and calls[0] > 4:
                b_win.arm.data.qpos[10] += extra_between
            return orig_snap()

        b_win._hold_snapshot = drifting_snap
        self.assertFalse(b_win.hold(completed=True))

    def test_hold_rejects_solver_velocity_over_guard_even_when_stationary(self):
        # Joint solver velocity at guard ceiling.
        b_joint = self._make_hold_backend(
            lambda b, _: b.arm.data.qvel.__setitem__(16, driver.HOLD_SOLVER_VEL_MAX)
        )
        self.assertFalse(b_joint.hold(completed=True))

        # Chassis linear solver velocity over guard.
        b_lin = self._make_hold_backend(
            lambda b, _: b.base_v.__setitem__(0, driver.HOLD_SOLVER_VEL_MAX * 1.1)
        )
        self.assertFalse(b_lin.hold(completed=True))

        # Chassis angular solver velocity over guard.
        b_ang = self._make_hold_backend(
            lambda b, _: b.base_v.__setitem__(5, -driver.HOLD_SOLVER_VEL_MAX * 1.1)
        )
        self.assertFalse(b_ang.hold(completed=True))

    def test_arm_torque_limits_match_menagerie_forcerange(self):
        expected = [float(v) for v in driver.mobile.g1.TAU_MAX] * 2
        # Verify reading from model.actuator_forcerange in all_arm_act order.
        forceranges = [(-1.0, 1.0)] * 2 + [(-v, v) for v in expected]
        act_ids = list(range(2, 16))
        model = SimpleNamespace(actuator_forcerange=forceranges)
        self.assertEqual(driver.arm_torque_limits(model, act_ids), expected)
        # Invalid zero range must fail closed.
        bad = list(forceranges)
        bad[5] = (0.0, 0.0)
        with self.assertRaises(RuntimeError):
            driver.arm_torque_limits(SimpleNamespace(actuator_forcerange=bad), act_ids)
        # Verify fallback skeleton MJCF encodes matching forcerange on all 14 arm actuators.
        with tempfile.TemporaryDirectory() as tmp:
            driver.skeleton(Path(tmp))
            tree = ET.parse(Path(tmp) / "g1.xml")
            by_name = {el.get("name"): el.get("forcerange") for el in tree.findall(".//actuator/*")}
            for jname, cap in zip(driver.ARM_JOINT_NAMES, expected):
                lo, hi = map(float, by_name[jname].split())
                self.assertEqual(max(abs(lo), abs(hi)), cap)
        # Verify against real Menagerie g1.xml actuator force ranges when cached locally.
        root = driver.cache()
        if root is not None:
            tree = ET.parse(Path(root) / "g1.xml")
            class_fr = {
                el.get("class"): el.find("general").get("forcerange")
                for el in tree.findall(".//default[@class]")
                if el.find("general") is not None and el.find("general").get("forcerange")
            }
            for jname, cap in zip(driver.ARM_JOINT_NAMES, expected):
                act = tree.find(f".//actuator/*[@joint='{jname}']")
                self.assertIsNotNone(act)
                fr = act.get("forcerange") or class_fr.get(act.get("class"))
                self.assertIsNotNone(fr)
                lo, hi = map(float, fr.split())
                self.assertEqual(max(abs(lo), abs(hi)), cap)


class AssetCacheTest(unittest.TestCase):
    def test_manifest_licenses_and_digests(self):
        self.assertGreater(len(room_assets.MANIFEST), 0)
        seen = set()
        for entry in room_assets.MANIFEST:
            self.assertIn(entry.license, room_assets.ALLOWED_LICENSES)
            self.assertNotIn("NC", entry.license)
            self.assertNotIn("ND", entry.license)
            self.assertTrue(entry.url.startswith("https://"))
            self.assertEqual(len(entry.sha256), 64)
            int(entry.sha256, 16)
            self.assertNotIn(entry.path, seen)
            seen.add(entry.path)

    def test_visual_assets_modes_and_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.assertEqual(room_assets.visual_assets_mode(root), "primitive_fallback")
            self.assertEqual(room_assets.visual_assets_mode(None), "primitive_fallback")

            payload = b"test-asset-bytes"
            entry_a = room_assets.AssetEntry(
                path="models/a.glb",
                url="https://example.invalid/a.glb",
                license="CC0-1.0",
                sha256=hashlib.sha256(payload).hexdigest(),
                source="Unit Test",
            )
            entry_b = room_assets.AssetEntry(
                path="models/b.glb",
                url="https://example.invalid/b.glb",
                license="CC0-1.0",
                sha256=hashlib.sha256(b"other").hexdigest(),
                source="Unit Test",
            )
            (root / "models").mkdir(parents=True)
            (root / "models/a.glb").write_bytes(payload)
            with (
                patch.object(room_assets, "MANIFEST", (entry_a, entry_b)),
                patch.object(
                    room_assets, "ASSETS_BY_PATH", {entry_a.path: entry_a, entry_b.path: entry_b}
                ),
            ):
                self.assertEqual(room_assets.visual_assets_mode(root), "partial_fallback")
                (root / "models/b.glb").write_bytes(b"corrupted")
                self.assertEqual(room_assets.visual_assets_mode(root), "partial_fallback")
                (root / "models/b.glb").write_bytes(b"other")
                self.assertEqual(room_assets.visual_assets_mode(root), "pbr_mesh_cache")

    def test_glb_loader_scales_and_falls_back_on_corruption(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy not installed in site-free python")
        verts = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 4.0, 0.0), (0.0, 0.0, 6.0)]
        faces = [(0, 1, 2), (0, 2, 3), (0, 3, 1), (1, 3, 2)]
        blob = _make_minimal_glb(verts, faces)
        entry = room_assets.AssetEntry(
            path="models/soda-can.glb",
            url="https://example.invalid/soda-can.glb",
            license="CC0-1.0",
            sha256=hashlib.sha256(blob).hexdigest(),
            source="Unit Test",
        )
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target = root / entry.path
            target.parent.mkdir(parents=True)
            target.write_bytes(blob)
            with patch.dict(room_assets.ASSETS_BY_PATH, {entry.path: entry}):
                loaded = room_assets.load_item_mesh(np, root, "can", [0.042, 0.042, 0.054])
                self.assertIsNotNone(loaded)
                pts, tris, _, style = loaded
                self.assertEqual(len(tris), 4)
                self.assertTrue(
                    np.allclose(pts.max(axis=0) - pts.min(axis=0), [0.042, 0.042, 0.054], atol=1e-5)
                )
                self.assertTrue(
                    np.allclose((pts.max(axis=0) + pts.min(axis=0)) * 0.5, 0.0, atol=1e-5)
                )
                self.assertEqual(len(style), 2)
                target.write_bytes(blob + b"x")
                self.assertIsNone(
                    room_assets.load_item_mesh(np, root, "can", [0.042, 0.042, 0.054])
                )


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
        r.lift = SimpleNamespace(qpos=[-driver.room.STROKE])
        floor_point = [*driver.room.world("shelf", 0.32, 0.18), 0.03]
        r.check_box("left", floor_point)

    def test_camera_mounts_sync_on_visual_update(self):
        backend = object.__new__(driver.RoomBackend)
        backend.apple = None
        backend.visuals = {}
        backend.mounts = {"head": Mock(), "left_wrist": Mock()}
        backend.aim = Mock()
        backend.sync_visuals()
        self.assertEqual(backend.aim.call_count, 2)

    def test_axis_spec(self):
        self.assertEqual(driver.axis_spec([1.0, 0.0, 0.0]), ("X", None))
        self.assertEqual(driver.axis_spec([0.0, 1.0, 0.0]), ("Y", None))
        tok, flip = driver.axis_spec([0.0, 0.0, -1.0])
        self.assertEqual(tok, "Z")
        self.assertIsNotNone(flip)

    def test_log(self):
        output = io.StringIO()
        r = SimpleNamespace(
            scene=driver.room.load_scene(),
            collision_geometry="primitive_fallback",
            visual_assets="pbr_mesh_cache",
            arm_tau=[0.1] * 14,
            arm_tracking_err=[0.001] * 14,
        )
        log = driver.PhysicsLog(r, output, "nominal", 7, kinematic_base=False)
        log.emit(dict(step=1))
        meta, frame = map(json.loads, output.getvalue().splitlines())
        self.assertEqual(
            meta,
            dict(
                scene="default",
                mobile_base=True,
                kinematic_base=False,
                seed=7,
                perturb="nominal",
                collision_geometry=r.collision_geometry,
                visual_assets=r.visual_assets,
            ),
        )
        self.assertEqual(frame["collision_geometry"], r.collision_geometry)
        self.assertEqual(frame["visual_assets"], r.visual_assets)
        self.assertEqual(len(frame["arm_tau_nm"]), 14)
        self.assertEqual(len(frame["arm_tracking_err_rad"]), 14)

    def test_warmup(self):
        with (
            patch.object(sys, "argv", ["driver", "--warmup", "--visual-dr", "--seed", "7"]),
            patch.object(driver.room_assets, "warmup") as asset_warmup,
            patch.object(driver.isaac, "run") as run,
        ):
            driver.main()
        asset_warmup.assert_called_once_with()
        args, stream, scene, backend, protocol = run.call_args.args
        self.assertTrue(args.visual_dr)
        self.assertEqual(args.seed, 7)
        self.assertIn("glass_cup", {o["id"] for o in scene["objects"]})
        self.assertEqual(len(scene["objects"]), 10)
        self.assertEqual(backend, driver.RoomBackend)
        self.assertEqual(protocol, driver.Driver)
        with stream as log:
            self.assertIsNone(log)

    def test_collision_message_hides_object_ids(self):
        backend = object.__new__(driver.RoomBackend)
        geom_names = {1: "chassis_body", 2: "can_1", 3: "desk_top"}
        r = SimpleNamespace(
            driving=True,
            lifting=False,
            robot_geoms={1},
            bimanual_geoms=set(),
            finger_geoms=set(),
            palm_geoms=set(),
            supports=set(),
            floor=0,
            handles=set(),
            graspable={2: "can_1"},
            carried=set(),
            base_collision=False,
            static_collision=False,
            model=SimpleNamespace(geom=lambda gid: SimpleNamespace(name=geom_names[gid])),
        )
        backend.arm = r
        hit_obj = backend.collision([(1, 2)])
        self.assertEqual(hit_obj, "contact with obstacle")
        self.assertNotIn("can_1", hit_obj)
        self.assertTrue(r.base_collision)
        self.assertFalse(r.static_collision)

        hit_static = backend.collision([(1, 3)])
        self.assertEqual(hit_static, "contact with obstacle")
        self.assertNotIn("desk_top", hit_static)
        self.assertTrue(r.base_collision)
        self.assertTrue(r.static_collision)

    def test_sim2real_camera_info_vs_true_render_aim(self):
        s2r = driver.perturb.PROFILES["sim2real"]
        true_pose = (-0.1, -0.1, math.pi / 4)
        odom = driver.perturb.OdometryDrift(s2r, 19, true_pose)
        odom.update((0.2, 0.05, math.pi / 4 + 0.3))
        handeye = driver.perturb.HandEyeBias(s2r, 19, driver.Planner.cameras)

        true_pos = [0.3, 0.1, 1.4]
        true_rot = [[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]

        class _Mat:
            def __init__(self, mat):
                self._mat = mat

            def reshape(self, *_):
                return self

            def tolist(self):
                return [list(row) for row in self._mat]

        class _Vec3:
            def __init__(self, vals):
                self._vals = vals

            def tolist(self):
                return list(self._vals)

        cam_obj = SimpleNamespace(xpos=_Vec3(true_pos), xmat=_Mat(true_rot))
        arm = object.__new__(driver.Planner)
        arm.data = SimpleNamespace(cam=lambda name: cam_obj)
        arm.model = SimpleNamespace(cam=lambda name: SimpleNamespace(fovy=[80.0]))
        arm.effects = SimpleNamespace(profile=s2r, odom=odom, handeye=handeye)

        backend = object.__new__(driver.RoomBackend)
        backend.arm = arm
        pos_op, rot_op = Mock(), Mock()
        backend.mounts = {"head": (pos_op, rot_op)}
        backend.F = SimpleNamespace(Vec3d=lambda *v: tuple(v))
        backend.quat = lambda m: m

        # aim() must keep the rendered USD camera on physical truth.
        backend.aim("head")
        pos_op.Set.assert_called_once_with(tuple(true_pos))
        rot_op.Set.assert_called_once_with(true_rot)

        # camera_info() must apply C = T_est * T_true^-1 and then handeye bias.
        info = driver.camera_info("head", backend)
        c_pos = odom.to_est_pos(true_pos)
        c_rot = odom.to_est_rot(true_rot)
        exp_pos, exp_rot = handeye.apply("head", c_pos, c_rot)
        self.assertEqual(info["extrinsics"]["pos"], exp_pos)
        self.assertEqual(info["extrinsics"]["rot_world_from_cam"], exp_rot)
        self.assertNotEqual(info["extrinsics"]["pos"], true_pos)

    def test_sim2real_depth_hole_hooks_and_base_inheritance(self):
        s2r = driver.perturb.PROFILES["sim2real"]
        harsh = driver.perturb.PROFILES["harsh"]
        self.assertIs(driver.RoomBackend.depth, driver.isaac.IsaacFrankaBackend.depth)
        self.assertIs(driver.RoomBackend.render, driver.isaac.IsaacFrankaBackend.render)

        backend = object.__new__(driver.RoomBackend)
        backend.spec = {
            "objects": [
                {"id": "custom_crystal", "depth": "transparent"},
                {"id": "custom_foil", "depth": "specular"},
                {"id": "plain_block"},
            ],
            "fixtures": [
                {"id": "cabinet", "handle_geom": "metal_bar", "depth": "specular"},
            ],
        }
        backend.cups = {"custom_crystal": SimpleNamespace(GetPath=lambda: "/cup_custom_crystal")}
        paths = backend._depth_hole_paths()
        self.assertEqual(
            paths,
            ("/cup_custom_crystal", "/custom_crystal", "/custom_foil", "/cabinet/metal_bar"),
        )
        backend.depth_hole_paths = paths

        # Under sim2real, specular surfaces trigger segmentation even when no glass cups exist.
        backend.perturb = "sim2real"
        backend.arm = SimpleNamespace(effects=SimpleNamespace(profile=s2r))
        backend.cups = {}
        self.assertTrue(backend.has_depth_holes())
        self.assertTrue(backend.depth_hole_label("/cup_custom_crystal"))
        self.assertTrue(backend.depth_hole_label("/custom_foil/visual_mesh"))
        self.assertTrue(backend.depth_hole_label("/cabinet/metal_bar"))
        self.assertFalse(backend.depth_hole_label("/plain_block/part_0"))

        # Under harsh, hooks delegate to base behavior (cups/shards only).
        backend.perturb = "harsh"
        backend.arm = SimpleNamespace(effects=SimpleNamespace(profile=harsh))
        self.assertFalse(backend.has_depth_holes())
        backend.cups = {"custom_crystal": True}
        self.assertTrue(backend.has_depth_holes())
        self.assertTrue(backend.depth_hole_label("/cup_custom_crystal"))
        self.assertFalse(backend.depth_hole_label("/custom_foil/visual_mesh"))
        self.assertFalse(backend.depth_hole_label("/cabinet/metal_bar"))

        # Base depth() passes self.perturb directly to depth.payload.
        backend.seed = 5
        backend.time = 0.0
        backend.perturb = "sim2real"
        backend.arm = SimpleNamespace(effects=SimpleNamespace(profile=s2r))
        backend.render = Mock(return_value=(None, [[0.5]], [[True]]))
        payload = Mock(return_value={"ok": True})
        fake_depth = SimpleNamespace(payload=payload)
        with (
            patch.dict(sys.modules, {"tools.drivers.depth": fake_depth}),
            patch.object(sys.modules["tools.drivers"], "depth", fake_depth, create=True),
        ):
            self.assertEqual(backend.depth("head"), {"ok": True})
        self.assertEqual(payload.call_args.kwargs["profile"], "sim2real")
        self.assertEqual(payload.call_args.kwargs["seed"], 5)

    def test_gravity_feedforward_and_torque_head_targets(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy not installed in site-free python")
        # 23 DOFs: 2 wheel, 1 lift, 14 arm, 2 head, 4 finger
        dof_names = (
            list(driver.WHEEL_JOINT_NAMES)
            + [driver.LIFT_JOINT_NAME]
            + list(driver.ARM_JOINT_NAMES)
            + list(driver.HEAD_JOINT_NAMES)
            + list(driver.FINGER_JOINT_NAMES)
        )
        ctrl = np.zeros(21, dtype=float)
        ctrl[18] = -0.2  # lift
        ctrl[0] = 0.4  # left shoulder pitch
        ctrl[19:21] = [0.3, -0.2]  # head_yaw, head_pitch
        tau_ff = np.zeros(23, dtype=float)
        tau_ff[20] = 190.0  # lift gravity force [N]
        tau_ff[0] = -5.0  # left shoulder pitch gravity torque [N m]
        tau_ff[22] = 0.07  # head_pitch gravity torque [N m]

        backend = object.__new__(driver.RoomBackend)
        backend.np = np
        backend.dof_names = dof_names
        backend.wheel_dof_idx = [0, 1]
        backend.lift_dof_idx = 2
        backend.arm_dof_idx = list(range(3, 17))
        backend.head_dof_idx = [17, 18]
        backend.finger_dof_idx = [19, 20, 21, 22]
        backend.finger_signs = np.array([1.0, -1.0, 1.0, -1.0])
        backend.wheel_braked = True
        backend.wheel_hold_q = np.zeros(2)
        backend.lift_dadr = 20
        backend.arm_stiffness = np.array(list(driver.ARM_STIFFNESS) * 2, dtype=float)
        backend.arm = SimpleNamespace(
            data=SimpleNamespace(ctrl=ctrl, qpos=np.zeros(23)),
            wheels=[16, 17],
            lift_ctrl=18,
            all_arm_act=list(range(14)),
            all_arm_dadr=list(range(14)),
            head_act=[19, 20],
            head_v=[21, 22],
            arms={"left": {"gact": 14}, "right": {"gact": 15}},
            nominal_gravity_bias=lambda: tau_ff,
        )

        pos, vel = backend._compose_dof_targets()
        self.assertAlmostEqual(pos[2], -0.2 + 190.0 / driver.LIFT_STIFFNESS)
        self.assertAlmostEqual(pos[3], 0.4 + (-5.0) / driver.ARM_STIFFNESS[0])
        self.assertAlmostEqual(pos[17], 0.3)
        self.assertAlmostEqual(pos[18], -0.2 + 0.07 / driver.room.HEAD_KP)
        self.assertTrue((vel == 0.0).all())

        # Verify look_head setpoint drives ctrl without kinematically mutating qpos/qvel.
        qpos_before = np.array([0.1, -0.1])
        qvel_before = np.array([0.0, 0.0])
        arm_sp = SimpleNamespace(
            command="look_head",
            wheels=[0, 1],
            head_q=[0, 1],
            head_v=[0, 1],
            data=SimpleNamespace(
                ctrl=np.zeros(4),
                qpos=qpos_before.copy(),
                qvel=qvel_before.copy(),
            ),
            _motion=Mock(),
        )
        backend.arm = arm_sp
        backend.setpoint(0.1)
        arm_sp._motion.assert_called_once_with(0.1)
        np.testing.assert_array_equal(arm_sp.data.qpos, qpos_before)
        np.testing.assert_array_equal(arm_sp.data.qvel, qvel_before)

        # Verify no kinematic head overwrite or disable_gravity=not is_base remains in driver source.
        src = Path(driver.__file__).read_text(encoding="utf-8")
        self.assertNotIn("disable_gravity=not is_base", src)
        self.assertNotIn("head_speed", src)

    def test_look_head_outside_tolerance_triggers_protective_stop(self):
        def _run_head_finish(actual_q):
            backend = object.__new__(driver.RoomBackend)
            backend.arm = arm = Mock(
                command="look_head",
                inject=False,
                duration=0.5,
                target=(0.5, -0.3),
                head_q=[0, 1],
                data=SimpleNamespace(qpos=_Vec(actual_q)),
            )
            arm.track.return_value = 0.5
            backend.step = Mock()
            backend.hit = None
            backend.check_arm_reflexes = Mock(return_value=None)
            backend.hold = Mock(return_value=True)
            return backend.advance()

        # Within HEAD_TOL_RAD succeeds.
        out = _run_head_finish([0.5 - 0.5 * driver.room.HEAD_TOL_RAD, -0.3])
        self.assertEqual(out["status"], "succeeded")

        # Beyond HEAD_TOL_RAD (e.g. blocked or stalled joint) raises recoverable ProtectiveStop.
        with self.assertRaisesRegex(driver.isaac.ProtectiveStop, "look_head outside tolerance"):
            _run_head_finish([0.5 - 2.0 * driver.room.HEAD_TOL_RAD, -0.3])

    def test_soft_finger_pad_material_applies_only_to_finger_geoms(self):
        class _Arr(list):
            def __getitem__(self, key):
                if isinstance(key, list):
                    return _Arr(super(_Arr, self).__getitem__(i) for i in key)
                return super().__getitem__(key)

            def __rmul__(self, other):
                return _Arr(other * v for v in self)

        mat_attrs = {}
        physx_attrs = {}
        bound_prims = []

        class _FakeMat:
            def __init__(self, path):
                self._path = path

            def GetPrim(self):
                return self._path

            def CreateSurfaceOutput(self):
                return Mock()

        class _FakeShader:
            def CreateIdAttr(self, *_):
                pass

            def CreateInput(self, *_):
                return Mock()

            def ConnectableAPI(self):
                return Mock()

        class _FakeMaterialAPI:
            @staticmethod
            def Apply(prim):
                api = SimpleNamespace()
                api.CreateStaticFrictionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(static=v)
                api.CreateDynamicFrictionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(dynamic=v)
                api.CreateRestitutionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(rest=v)
                return api

        class _FakePhysxMaterialAPI:
            @staticmethod
            def Apply(prim):
                api = SimpleNamespace()
                api.CreateCompliantContactStiffnessAttr = lambda v: physx_attrs.setdefault(prim, {}).update(
                    stiffness=v
                )
                api.CreateCompliantContactDampingAttr = lambda v: physx_attrs.setdefault(prim, {}).update(
                    damping=v
                )
                api.CreateCompliantContactAccelerationSpringAttr = lambda v: physx_attrs.setdefault(
                    prim, {}
                ).update(accel=v)
                return api

        class _FakeBindingAPI:
            @staticmethod
            def Apply(prim):
                return SimpleNamespace(Bind=lambda mat: bound_prims.append((prim, mat._path)))

        geoms = {
            10: SimpleNamespace(
                name="left_finger_a",
                contype=[1],
                quat=_Arr([1.0, 0.0, 0.0, 0.0]),
                type=[6],
                size=_Arr([0.011, 0.006, 0.024]),
                pos=[0.0, 0.006, 0.0],
            ),
            11: SimpleNamespace(
                name="left_palm",
                contype=[1],
                quat=_Arr([1.0, 0.0, 0.0, 0.0]),
                type=[6],
                size=_Arr([0.015, 0.044, 0.012]),
                pos=[0.065, 0.0, -0.022],
            ),
        }
        backend = object.__new__(driver.RoomBackend)
        backend.stage = object()
        backend.materials = {}
        backend.geom_ids = {}
        backend.Shade = SimpleNamespace(
            Material=SimpleNamespace(Define=lambda _s, p: _FakeMat(p)),
            Shader=SimpleNamespace(Define=lambda _s, _p: _FakeShader()),
            MaterialBindingAPI=_FakeBindingAPI,
        )
        backend.Sdf = SimpleNamespace(ValueTypeNames=SimpleNamespace(Color3f="c3f", Float="f"))
        backend.P = SimpleNamespace(MaterialAPI=_FakeMaterialAPI)
        backend.X = SimpleNamespace(PhysxMaterialAPI=_FakePhysxMaterialAPI)
        backend.shape = Mock(side_effect=lambda path, *_a, **_kw: f"prim:{path}")
        backend.arm = SimpleNamespace(
            finger_geoms={10},
            mj=SimpleNamespace(mjtGeom=SimpleNamespace(mjGEOM_MESH=7, mjGEOM_CYLINDER=5, mjGEOM_SPHERE=2)),
            R=SimpleNamespace(from_quat=lambda _q: SimpleNamespace(as_matrix=lambda: [[1, 0, 0], [0, 1, 0], [0, 0, 1]])),
            model=SimpleNamespace(geom=lambda idx: geoms[idx]),
        )

        backend.robot_geom("/G1/left_finger_a/g10", 10)
        backend.robot_geom("/G1/left_wrist_yaw_link/g11", 11)

        # Only the finger geom receives the compliant PhysX material derived from room_scenes.
        self.assertEqual(len(bound_prims), 1)
        self.assertEqual(bound_prims[0][0], "prim:/G1/left_finger_a/g10")
        mat_path = bound_prims[0][1]
        self.assertEqual(mat_attrs[mat_path], dict(static=1.6, dynamic=1.6, rest=0.0))
        self.assertEqual(
            physx_attrs[mat_path],
            dict(
                stiffness=float(driver.room.FINGER_PAD_STIFFNESS_NM)
                / driver.room.FINGER_PAD_BOX_CONTACTS,
                damping=float(driver.room.FINGER_PAD_DAMPING_NSM)
                / driver.room.FINGER_PAD_BOX_CONTACTS,
                accel=False,
            ),
        )
        # Non-finger geom gets standard friction=1.0 and no compliant material binding.
        self.assertEqual(backend.shape.call_args_list[0].args[-1], 1.6)
        self.assertEqual(backend.shape.call_args_list[1].args[-1], 1.0)

    def test_compliant_wheel_and_finger_share_material_helper(self):
        class _Arr(list):
            def __getitem__(self, key):
                if isinstance(key, list):
                    return _Arr(super(_Arr, self).__getitem__(i) for i in key)
                return super().__getitem__(key)

            def __rmul__(self, other):
                return _Arr(other * v for v in self)

        mat_attrs = {}
        physx_attrs = {}
        contact_offsets = {}
        bound_prims = []

        class _FakeMat:
            def __init__(self, path):
                self._path = path

            def GetPrim(self):
                return self._path

            def CreateSurfaceOutput(self):
                return Mock()

        class _FakeShader:
            def CreateIdAttr(self, *_):
                pass

            def CreateInput(self, *_):
                return Mock()

            def ConnectableAPI(self):
                return Mock()

        class _FakeMaterialAPI:
            @staticmethod
            def Apply(prim):
                api = SimpleNamespace()
                api.CreateStaticFrictionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(static=v)
                api.CreateDynamicFrictionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(dynamic=v)
                api.CreateRestitutionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(rest=v)
                return api

        class _FakePhysxMaterialAPI:
            @staticmethod
            def Apply(prim):
                api = SimpleNamespace()
                api.CreateCompliantContactStiffnessAttr = lambda v: physx_attrs.setdefault(prim, {}).update(
                    stiffness=v
                )
                api.CreateCompliantContactDampingAttr = lambda v: physx_attrs.setdefault(prim, {}).update(
                    damping=v
                )
                api.CreateCompliantContactAccelerationSpringAttr = lambda v: physx_attrs.setdefault(
                    prim, {}
                ).update(accel=v)
                return api

        class _FakeBindingAPI:
            @staticmethod
            def Apply(prim):
                return SimpleNamespace(Bind=lambda mat: bound_prims.append((prim, mat._path)))

        geoms = {
            10: SimpleNamespace(
                name="left_finger_a",
                contype=[1],
                quat=_Arr([1.0, 0.0, 0.0, 0.0]),
                type=[6],
                size=_Arr([0.011, 0.006, 0.024]),
                pos=[0.0, 0.006, 0.0],
            ),
            11: SimpleNamespace(
                name="left_wheel",
                contype=[1],
                quat=_Arr([1.0, 0.0, 0.0, 0.0]),
                type=[5],
                size=_Arr([0.075, 0.003, 0.0]),
                pos=[0.0, 0.0, 0.0],
            ),
            12: SimpleNamespace(
                name="right_wheel",
                contype=[1],
                quat=_Arr([1.0, 0.0, 0.0, 0.0]),
                type=[5],
                size=_Arr([0.075, 0.003, 0.0]),
                pos=[0.0, 0.0, 0.0],
            ),
            13: SimpleNamespace(
                name="left_palm",
                contype=[1],
                quat=_Arr([1.0, 0.0, 0.0, 0.0]),
                type=[6],
                size=_Arr([0.015, 0.044, 0.012]),
                pos=[0.065, 0.0, -0.022],
            ),
        }
        backend = object.__new__(driver.RoomBackend)
        backend.stage = object()
        backend.materials = {}
        backend.geom_ids = {}
        backend.Shade = SimpleNamespace(
            Material=SimpleNamespace(Define=lambda _s, p: _FakeMat(p)),
            Shader=SimpleNamespace(Define=lambda _s, _p: _FakeShader()),
            MaterialBindingAPI=_FakeBindingAPI,
        )
        backend.Sdf = SimpleNamespace(ValueTypeNames=SimpleNamespace(Color3f="c3f", Float="f"))
        backend.P = SimpleNamespace(MaterialAPI=_FakeMaterialAPI)
        backend.X = SimpleNamespace(
            PhysxMaterialAPI=_FakePhysxMaterialAPI,
            PhysxCollisionAPI=lambda prim: SimpleNamespace(
                CreateContactOffsetAttr=lambda v: contact_offsets.__setitem__(prim, v)
            ),
        )
        backend.shape = Mock(side_effect=lambda path, *_a, **_kw: f"prim:{path}")
        backend.arm = SimpleNamespace(
            finger_geoms={10},
            mj=SimpleNamespace(mjtGeom=SimpleNamespace(mjGEOM_MESH=7, mjGEOM_CYLINDER=5, mjGEOM_SPHERE=2)),
            R=SimpleNamespace(from_quat=lambda _q: SimpleNamespace(as_matrix=lambda: [[1, 0, 0], [0, 1, 0], [0, 0, 1]])),
            model=SimpleNamespace(geom=lambda idx: geoms[idx]),
        )

        # Both finger pads and drive wheels dispatch through the shared _paint_compliant_material helper.
        self.assertFalse(hasattr(driver.RoomBackend, "_paint_compliant_finger_pad"))
        calls = []
        orig_helper = backend._paint_compliant_material

        def _spy(prim, color, friction, stiffness, damping):
            calls.append((prim, color, friction, stiffness, damping))
            return orig_helper(prim, color, friction, stiffness, damping)

        backend._paint_compliant_material = _spy

        backend.robot_geom("/G1/left_finger_a/g10", 10)
        backend.robot_geom("/G1/left_wheel/g11", 11)
        backend.robot_geom("/G1/right_wheel/g12", 12)
        backend.robot_geom("/G1/left_wrist_yaw_link/g13", 13)

        self.assertEqual(len(calls), 3)
        self.assertEqual(calls[0], ("prim:/G1/left_finger_a/g10", "dark", 1.6, 1000.0, 10.0))
        self.assertEqual(
            calls[1],
            (
                "prim:/G1/left_wheel/g11",
                "dark",
                1.2,
                driver.WHEEL_TIRE_CONTACT_STIFFNESS,
                driver.WHEEL_TIRE_CONTACT_DAMPING,
            ),
        )
        self.assertEqual(
            calls[2],
            (
                "prim:/G1/right_wheel/g12",
                "dark",
                1.2,
                driver.WHEEL_TIRE_CONTACT_STIFFNESS,
                driver.WHEEL_TIRE_CONTACT_DAMPING,
            ),
        )

        # Finger pad preserves exact friction=1.6, stiffness=1000.0, damping=10.0, accel=False.
        self.assertEqual(len(bound_prims), 3)
        finger_mat = bound_prims[0][1]
        self.assertEqual(mat_attrs[finger_mat], dict(static=1.6, dynamic=1.6, rest=0.0))
        self.assertEqual(physx_attrs[finger_mat], dict(stiffness=1000.0, damping=10.0, accel=False))

        # Both drive wheels share one cached compliant tire material with friction=1.2 and contactOffset=0.001.
        left_wheel_mat = bound_prims[1][1]
        right_wheel_mat = bound_prims[2][1]
        self.assertEqual(left_wheel_mat, right_wheel_mat)
        self.assertNotEqual(left_wheel_mat, finger_mat)
        self.assertEqual(mat_attrs[left_wheel_mat], dict(static=1.2, dynamic=1.2, rest=0.0))
        self.assertEqual(
            physx_attrs[left_wheel_mat],
            dict(
                stiffness=driver.WHEEL_TIRE_CONTACT_STIFFNESS,
                damping=driver.WHEEL_TIRE_CONTACT_DAMPING,
                accel=False,
            ),
        )
        self.assertEqual(
            contact_offsets,
            {"prim:/G1/left_wheel/g11": 0.001, "prim:/G1/right_wheel/g12": 0.001},
        )
        # Palm geom keeps standard friction=1.0 and receives no compliant material.
        self.assertEqual(backend.shape.call_args_list[3].args[-1], 1.0)

    def test_carpet_shared_data_material_and_collision_whitelist(self):
        # 1. Both drivers consume the exact same room_scenes carpet definition (<= 10 mm threshold).
        self.assertIs(driver.room.CARPET, driver.mobile.room.CARPET)
        self.assertLessEqual(driver.room.CARPET["threshold_height_m"], 0.010)
        self.assertGreater(driver.room.CARPET["threshold_height_m"], 0.0)

        # 2. Wheel/caster contact with carpet geoms is traversable; arm contact still trips static_collision.
        backend = object.__new__(driver.RoomBackend)
        backend.arm = r = SimpleNamespace(
            robot_geoms={1, 2, 7},
            supports={7},
            floor=8,
            floor_geoms={8, 9, 10},
            bimanual_geoms={2},
            finger_geoms={2},
            palm_geoms=set(),
            carried=set(),
            graspable={},
            handles=set(),
            driving=True,
            lifting=False,
            base_collision=False,
            static_collision=False,
        )
        self.assertIsNone(backend.collision([(7, 9)]))
        self.assertFalse(r.static_collision)
        self.assertEqual(backend.collision([(2, 9)]), "contact with obstacle")
        self.assertTrue(r.static_collision)

        # 3. _paint_carpet binds static/dynamic friction from room_scenes.CARPET with no external assets.
        mat_attrs = {}
        bound = []

        class _FakeMat:
            def __init__(self, path):
                self._path = path

            def GetPrim(self):
                return self._path

            def CreateSurfaceOutput(self):
                return Mock()

        class _FakeShader:
            def CreateIdAttr(self, *_):
                pass

            def CreateInput(self, *_):
                return Mock()

            def ConnectableAPI(self):
                return Mock()

        class _FakeMaterialAPI:
            @staticmethod
            def Apply(prim):
                api = SimpleNamespace()
                api.CreateStaticFrictionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(static=v)
                api.CreateDynamicFrictionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(dynamic=v)
                api.CreateRestitutionAttr = lambda v: mat_attrs.setdefault(prim, {}).update(rest=v)
                return api

        backend.stage = object()
        backend.tint = (1.0, 1.0, 1.0)
        backend.materials = {}
        backend.Shade = SimpleNamespace(
            Material=SimpleNamespace(Define=lambda _s, p: _FakeMat(p)),
            Shader=SimpleNamespace(Define=lambda _s, _p: _FakeShader()),
            MaterialBindingAPI=SimpleNamespace(
                Apply=lambda prim: SimpleNamespace(Bind=lambda mat: bound.append((prim, mat._path)))
            ),
        )
        backend.Sdf = SimpleNamespace(ValueTypeNames=SimpleNamespace(Color3f="c3f", Float="f"))
        backend.P = SimpleNamespace(MaterialAPI=_FakeMaterialAPI)

        backend._paint_carpet("prim:/Room/carpet", driver.room.CARPET)
        self.assertEqual(len(bound), 1)
        mat_path = bound[0][1]
        expected_mu = float(driver.room.CARPET["sliding_friction"])
        self.assertEqual(
            mat_attrs[mat_path], dict(static=expected_mu, dynamic=expected_mu, rest=0.0)
        )

        # 4. Shared parking-brake stiffness and engage speed match room_scenes, and neither
        # drive controller nor Isaac setpoint cheats by checking carpet location.
        self.assertEqual(driver.WHEEL_BRAKE_STIFFNESS, driver.room.WHEEL_BRAKE_STIFFNESS_NM_RAD)
        self.assertEqual(
            driver.WHEEL_BRAKE_ENGAGE_SPEED, driver.room.WHEEL_BRAKE_ENGAGE_SPEED_RAD_S
        )
        for mod in (driver, driver.mobile):
            src = Path(mod.__file__).read_text(encoding="utf-8")
            self.assertNotIn("CARPET_ROLLING_FRICTION", src)

    def test_shatter_glass_cli_and_proxy_behavior(self):
        # 1. CLI defaults shatter_glass=False and forwards True only when explicitly passed.
        for argv, expected in (
            (["driver", "--scene", "room:r4_occluded_and_drawer_access"], False),
            (["driver", "--scene", "room:r4_occluded_and_drawer_access", "--shatter-glass"], True),
        ):
            with (
                patch.object(sys, "argv", argv),
                patch.object(driver.isaac, "run") as run,
            ):
                driver.main()
            self.assertIs(run.call_args.kwargs["shatter_glass"], expected)

        # 2. _check_glass_shatter triggers shatter() only on rules.rs violation and marks state.
        backend = object.__new__(driver.RoomBackend)
        backend.arm = SimpleNamespace(shattered=set(), effects=None)
        backend.glass_rules = {"glass_cup": driver.room.RoomGlassRule("glass_cup")}
        shattered_keys = []

        def _fake_shatter(key):
            shattered_keys.append(key)
            backend.arm.shattered.add(key)

        backend.shatter = _fake_shatter
        safe = dict(pos=[1.0, 0.0, 0.77], tilt_deg=0.0, speed=0.0, hand_n=0.0, other_n=1.0)
        backend._check_glass_shatter(({"glass_cup": safe}, None, None, False))
        self.assertEqual(shattered_keys, [])
        self.assertEqual(backend.arm.shattered, set())

        broken = dict(safe, other_n=driver.room.FRAGILE_MAX_OTHER_CONTACT_N + 0.5)
        backend._check_glass_shatter(({"glass_cup": broken}, None, None, False))
        self.assertEqual(shattered_keys, ["glass_cup"])
        self.assertIn("glass_cup", backend.arm.shattered)
        # Subsequent frames do not re-trigger.
        backend._check_glass_shatter(({"glass_cup": broken}, None, None, False))
        self.assertEqual(shattered_keys, ["glass_cup"])

        # 3. Depth holes include /shard_ via inherited label check and contacts() ignores shards.
        backend.depth_hole_paths = ("/cup_glass_cup", "/glass_cup")
        self.assertTrue(backend.depth_hole_label("/shard_glass_cup_0"))
        backend.geom_ids = {"/G1/left_finger_a": 1, "/Room/desk": 2}
        backend.path = str
        backend.arm.impulses = []
        hdr = SimpleNamespace(
            num_contact_data=1,
            contact_data_offset=0,
            collider0="/G1/left_finger_a",
            collider1="/shard_glass_cup_0",
        )
        backend.contacts([hdr], [])
        self.assertEqual(backend.arm.impulses, [])

    def test_under_desk_drawer_shared_geometry_and_rail_limits(self):
        """Verify Isaac room driver reads drawer housing, mass, and slide limits from room_scenes/MJCF."""
        world = ET.Element("worldbody")
        driver.room.furniture(world)
        housing_names = {name for name, *_ in driver.room.DRAWER_HOUSING}
        world_geom_names = {g.get("name") for g in world.findall("geom")}
        self.assertTrue(housing_names.issubset(world_geom_names))

        drawer_body = world.find("body[@name='desk_drawer']")
        self.assertIsNotNone(drawer_body)
        jnt = drawer_body.find("joint[@name='desk_drawer']")
        lo_str, hi_str = jnt.get("range").split()
        self.assertAlmostEqual(float(lo_str), 0.0, places=9)
        self.assertAlmostEqual(float(hi_str), driver.room.DRAWER_MAX_Q, places=9)
        drawer_geom_names = {g.get("name") for g in drawer_body.findall("geom")}
        self.assertIn("pull", drawer_geom_names)
        self.assertIn("pull_neck", drawer_geom_names)

        # Ensure isaac_room_driver.py has no hardcoded legacy drawer limit (-0.165) or mass (0.27).
        src = Path(driver.__file__).read_text(encoding="utf-8")
        self.assertNotIn("-0.165", src)
        self.assertNotIn("xpos, 0.27)", src)
        self.assertIn("r.model.jnt_range[r.model.joint(DRAWER).id]", src)
        self.assertIn("float(r.model.body(DRAWER).mass[0])", src)
