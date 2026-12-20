"""Flexiv Rizon 4 driver checks (MuJoCo simulation only). Offline tests need neither MuJoCo
nor the Menagerie files.

Set EFFERENT_FLEXIV_LIVE=1 and run with the MuJoCo Python (docs/flexiv-sim.md) to also
step the real arm: python -m unittest tools.drivers.test_flexiv_driver
"""

import ast
import hashlib
import io
import json
import math
import os
import re
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tools.drivers import fetch_flexiv_assets as fetch
from tools.drivers import flexiv_mujoco_driver as fd
from tools.drivers import flexiv_scene
from tools.drivers import franka_mujoco_driver as tabletop
from tools.drivers import g1_mujoco_driver
from tools.drivers import mujoco_scenes as scenes
from tools.drivers import universal_scenes as universal
from tools.drivers import xarm7_mujoco_driver

LIVE = os.environ.get("EFFERENT_FLEXIV_LIVE") == "1"
HERE = Path(__file__).parent


class HelloTest(unittest.TestCase):
    def test_hello_declares_a_simulated_recoverable_seven_axis_arm(self):
        self.assertEqual((fd.HELLO["driver"], fd.HELLO["robot"]), ("mujoco-flexiv", "flexiv-rizon4"))
        self.assertEqual(fd.HELLO["deadman_ms"], 500)
        caps = fd.HELLO["capabilities"]
        self.assertIs(caps["simulated"], True)
        self.assertIs(caps["recover"], True)
        self.assertEqual([c["name"] for c in caps["commands"]], ["move_ee", "move_j", "grip"])
        self.assertEqual(caps["observations"], ["state", "image", "depth"])
        self.assertEqual(caps["probe"]["hold_pos"], "/tcp/pos")
        start = caps["probe"]["start"]
        self.assertEqual(tabletop.parse(start["command"], start["args"]), ([0.12, 0.2, 0.2], None))

    def test_limits_follow_flexiv_description(self):
        self.assertEqual(fd.TAU_MAX, [123, 123, 64, 64, 39, 39, 39])
        self.assertEqual(fd.QD_MAX[:2], [2.0944, 2.0944])
        self.assertAlmostEqual(-2.8798 + fd.LIMIT_MARGIN, -2.7925)  # joint 1 soft lower limit

    def test_one_shared_stop_and_protocol_path(self):
        # No Flexiv copy of the hold, deadman, fault or recover logic.
        self.assertIs(fd.Driver, xarm7_mujoco_driver.Driver)
        self.assertTrue(issubclass(fd.Driver, g1_mujoco_driver.Driver))
        self.assertIs(fd.Driver.parse, tabletop.parse)
        self.assertEqual(fd.Driver.cameras, ("desk", "studio", "wrist"))
        self.assertTrue(issubclass(fd.Arm, tabletop.Arm))
        for name in ("hold", "still", "start", "setpoint", "collision", "solve", "plan_ee"):
            self.assertNotIn(name, vars(fd.Arm), name)


class SimulationOnlyTest(unittest.TestCase):
    """No path to hardware: no SDK, socket, serial or CAN import in any Flexiv module."""

    def test_no_hardware_imports(self):
        allowed = {
            "argparse", "copy", "hashlib", "math", "os", "sys", "tempfile", "time",
            "contextlib", "pathlib", "urllib.request", "xml.etree.ElementTree",
            "flexiv_scene", "mujoco_driver", "mujoco_scenes", "fetch_flexiv_assets",
            "franka_scene", "franka_mujoco_driver", "xarm7_mujoco_driver", "universal_scenes",
        }
        for name in ("flexiv_mujoco_driver.py", "flexiv_scene.py", "fetch_flexiv_assets.py"):
            tree = ast.parse((HERE / name).read_text(encoding="utf-8"))
            imported = set()
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    imported |= {a.name for a in node.names}
                elif isinstance(node, ast.ImportFrom):
                    imported |= {a.name for a in node.names} if node.level else {node.module}
            imported -= {"numpy", "mujoco", "PIL"}  # imported lazily by the bench helpers
            self.assertLessEqual(imported, allowed, name)

    def test_docstrings_say_simulation_only(self):
        self.assertIn("MuJoCo simulation only, never tested on physical hardware", fd.__doc__)
        self.assertIn("Never run on physical hardware", fd.__doc__)
        self.assertIn("MuJoCo simulation only", flexiv_scene.__doc__)
        self.assertIn("MuJoCo simulation only", fetch.__doc__)


class ProtocolTest(unittest.TestCase):
    def test_a_protective_stop_needs_recover(self):
        arm = Mock()
        arm.hold.return_value = True
        driver = fd.Driver(arm)
        driver.handle({"op": "start", "command": "move_j", "args": {"q": fd.INITIAL_Q}})
        arm.start.assert_called_once_with("move_j", fd.INITIAL_Q)
        driver.stop("aborted", "collision reflex: link5 hit box", "recoverable")
        fault = {"error": "collision reflex: link5 hit box", "fault": "recoverable"}
        self.assertEqual(driver.handle({"op": "alive"}), fault)
        self.assertEqual(driver.handle({"op": "recover"}), {"ok": True})
        self.assertEqual(driver.handle({"op": "alive"}), {"ok": True})


class AssetTest(unittest.TestCase):
    def test_manifest_is_pinned_and_licensed(self):
        self.assertEqual(fetch.COMMIT, "c78175e250ba36b0c131b8886bdce64eb77bb22a")
        self.assertEqual(fetch.SUBDIR, "flexiv_rizon4")
        for name in ("LICENSE", "README.md", "flexiv_rizon4.xml"):
            self.assertIn(name, fetch.FILES)
        self.assertIn("Apache-2.0", fetch.SOURCE)
        self.assertIn("BSD", fetch.SOURCE)
        self.assertEqual(sum(n.endswith(".obj") for n in fetch.FILES), 14)
        for name, digest in fetch.FILES.items():
            self.assertRegex(digest, r"^[0-9a-f]{64}$")
            self.assertFalse(name.startswith("/") or ".." in name, name)

    def test_missing_and_tampered_files_are_detected(self):
        data = b"rizon"
        files = {"a.txt": hashlib.sha256(data).hexdigest(), "assets/b.obj": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files):
            root = Path(tmp)
            self.assertEqual(fetch.missing(root), ["a.txt", "assets/b.obj"])
            (root / "a.txt").write_bytes(data)
            (root / "assets").mkdir()
            (root / "assets/b.obj").write_bytes(data)
            self.assertEqual(fetch.missing(root), ["assets/b.obj"])

    def test_download_refuses_a_bad_hash_and_leaves_no_file(self):
        files = {"a.txt": "0" * 64}
        with tempfile.TemporaryDirectory() as tmp, patch.object(fetch, "FILES", files), patch.object(
            fetch.urllib.request, "urlopen", return_value=io.BytesIO(b"x")
        ):
            with self.assertRaises(ValueError):
                fetch.download(Path(tmp), "a.txt")
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_cache_holds_the_upstream_license_and_every_mesh(self):
        root = fetch.default_dir()
        if not (root / "flexiv_rizon4.xml").is_file():
            self.skipTest("Menagerie files not fetched")
        self.assertEqual(fetch.missing(root), [])
        self.assertIn("Apache License", (root / "LICENSE").read_text())
        self.assertIn("Apache-2.0", (root / "SOURCE.txt").read_text())
        files = set(re.findall(r'file="([^"]+)"', (root / "flexiv_rizon4.xml").read_text()))
        self.assertEqual(len(files), 14)
        self.assertLessEqual({f"assets/{f}" for f in files}, set(fetch.FILES))


class SceneTest(unittest.TestCase):
    def test_keepout_scene_is_valid_and_fresh(self):
        scene = flexiv_scene.load_scene("keepout")
        self.assertEqual(scene["name"], "keepout")
        self.assertEqual([z["kind"] for z in scene["zones"]], ["target", "keep_out"])
        scene["zones"].clear()
        self.assertEqual(len(flexiv_scene.load_scene("keepout")["zones"]), 2)
        self.assertIsNone(flexiv_scene.load_scene("default"))
        self.assertEqual(flexiv_scene.load_scene("a2_fragile")["name"], "a2_fragile")
        with self.assertRaises(ValueError):
            flexiv_scene.load_scene("keepout", mirror_y=True)


@unittest.skipUnless(LIVE, "set EFFERENT_FLEXIV_LIVE=1 (needs MuJoCo and fetched assets)")
class LiveTest(unittest.TestCase):
    """Steps the real model without wall-clock pacing."""

    @classmethod
    def setUpClass(cls):
        import mujoco

        cls.mj = mujoco
        cls.sleep = patch.object(tabletop.time, "sleep", lambda s: None)
        cls.sleep.start()

    @classmethod
    def tearDownClass(cls):
        cls.sleep.stop()

    def arm(self, scene=None, log=None):
        return fd.Arm(self.mj, flexiv_scene.load_scene(scene) if scene else None, log)

    def test_tower_stays_stacked_at_rest(self):
        arm = self.arm("f2_tower")
        self.assertIn(arm.model.geom("base_0").id, arm.static)
        self.assertNotIn(arm.model.geom("base").id, arm.static)
        blocks = [arm.data.body(name) for name in ("base", "mid", "top")]
        start = [body.xpos.copy() for body in blocks]
        while arm.data.time < 1.0:
            arm.step(None)
        for body, pos in zip(blocks, start):
            self.assertLess(math.dist(body.xpos, pos), 0.002)

    def run_goal(self, arm, command, args, limit=8.0):
        arm.start(command, tabletop.parse(command, args))
        goal, t0 = {"status": "executing"}, arm.data.time
        while goal["status"] == "executing" and arm.data.time - t0 < limit:
            arm.step(goal)
        return goal

    def tcp(self, arm):
        return arm.data.site_xpos[arm.site].copy()

    def test_model_edits(self):
        arm = self.arm()
        m = arm.model
        self.assertEqual((m.nu, m.nq), (8, 16))
        self.assertEqual(m.body(m.body("hand").parentid[0]).name, "link7")
        self.assertEqual(m.actuator("joint1").gainprm[0], 289 * flexiv_scene.SERVO_FREQ_SCALE**2)
        self.assertFalse(m.jnt_actfrclimited[:7].any())
        self.assertEqual(arm.data.ncon, 0)

    def test_home_and_probe(self):
        arm = self.arm()
        self.assertLess(math.dist(self.tcp(arm), tabletop.HOME_TCP), 1e-4)
        goal = self.run_goal(arm, "move_ee", {"pos": [0.12, 0.2, 0.2]})
        self.assertEqual(goal["status"], "succeeded", goal)
        self.assertLess(goal["pos_err_mm"], 1)
        state = json.loads(json.dumps(arm.state()))
        self.assertEqual((len(state["q"]), len(state["qd"])), (9, 9))
        self.assertTrue(state["gripper"]["open"])

    def test_cancel_confirms_a_still_arm_and_tcp(self):
        arm = self.arm()
        arm.start("move_ee", tabletop.parse("move_ee", {"pos": [0.12, 0.2, 0.2]}))
        goal = {"status": "executing"}
        for _ in range(300):
            arm.step(goal)
        self.assertGreater(abs(arm.data.qvel[:7]).max(), 0.1)
        self.assertTrue(arm.hold(goal))
        held = self.tcp(arm)
        for _ in range(500):
            arm.step(None)
        self.assertLess(1000 * math.dist(held, self.tcp(arm)), 0.1)

    def test_pick_lift_cancel_keeps_the_box(self):
        arm = self.arm()
        for command, args in (
            ("move_ee", {"pos": [0.36, 0.0, 0.035]}),
            ("grip", {"action": "close"}),
        ):
            self.assertEqual(self.run_goal(arm, command, args)["status"], "succeeded")
        self.assertTrue(arm.gripper()["holding"])
        arm.start("move_ee", tabletop.parse("move_ee", {"pos": [0.36, 0.0, 0.28]}))
        goal = {"status": "executing"}
        for _ in range(250):
            arm.step(goal)
        self.assertTrue(arm.hold(goal))
        for _ in range(500):
            arm.step(None)
        self.assertGreater(arm.data.body("box").xpos[2], 0.05)
        self.assertTrue(arm.gripper()["holding"])

    def test_midair_glass_cancel_latches_and_holds_payload(self):
        # An uncompensated held glass creeps at >2 mrad/s under pure damping; bounded LATCH_S
        # must latch the servos so cancel confirms without false fatal and keeps the glass.
        for mass_kg in (0.12, 0.18):
            with self.subTest(mass_kg=mass_kg):
                scene = universal.load("universal:u2_2_glass_midair_letgo", "flexiv",
                                       flexiv_scene.load_scene)
                for obj in scene["objects"]:
                    if obj["id"] == "glass":
                        obj["mass_kg"] = mass_kg
                arm = fd.Arm(self.mj, scene)
                gx, gy = arm.data.body("glass").xpos[:2].tolist()
                zone = scene["zones"][0]
                tx = 0.5 * (zone["lo"][0] + zone["hi"][0])
                ty = 0.5 * (zone["lo"][1] + zone["hi"][1])
                for command, args in (
                    ("move_ee", {"pos": [gx, gy, 0.18]}),
                    ("move_ee", {"pos": [gx, gy, 0.045]}),
                    ("grip", {"action": "close"}),
                    ("move_ee", {"pos": [gx, gy, 0.18]}),
                ):
                    self.assertEqual(self.run_goal(arm, command, args)["status"], "succeeded")
                self.assertTrue(arm.gripper()["holding"])
                self.assertEqual(arm.gripper()["holding_id"], "glass")

                ctl = fd.Driver(arm)
                gid = ctl.handle({
                    "op": "start",
                    "command": "move_ee",
                    "args": {"pos": [tx, ty, 0.18]},
                })["goal_id"]
                goal = ctl.goals[gid]
                for _ in range(int(round(0.45 * arm.duration / arm.dt))):
                    ctl.handle({"op": "alive"})
                    arm.step(goal)
                self.assertEqual(goal["status"], "executing")
                self.assertGreater(abs(arm.data.qvel[:7]).max(), 0.1)

                canceled = ctl.handle({"op": "cancel", "goal_id": gid})
                self.assertEqual(canceled["status"], "canceled")
                self.assertIs(canceled["confirmed"], True)
                self.assertTrue(arm.still())
                self.assertEqual(ctl.handle({"op": "alive"}), {"ok": True})

                held = self.tcp(arm)
                max_drift_mm = 0.0
                for _ in range(int(round(1.0 / arm.dt))):
                    arm.step(None)
                    max_drift_mm = max(max_drift_mm, 1000.0 * math.dist(held, self.tcp(arm)))
                self.assertLess(max_drift_mm, 2.0)
                self.assertTrue(arm.gripper()["holding"])
                self.assertEqual(arm.gripper()["holding_id"], "glass")
                self.assertGreater(arm.data.body("glass").xpos[2], 0.10)

    def test_unreachable_singular_limit_and_table_paths_are_refused(self):
        arm = self.arm()
        q0 = arm.data.ctrl[:7].copy()
        for args, error in (
            ({"pos": [0.08, 0.0, 0.25]}, "out of reach"),
            ({"pos": [0.08, 0.0, 0.32]}, "joint 4 would reach its limit"),
            ({"pos": [0.36, 0.0, 0.03], "quat_xyzw": [1, 0, 0, 0]}, "link6 into the table"),
        ):
            with self.assertRaisesRegex(ValueError, error):
                arm.start("move_ee", tabletop.parse("move_ee", args))
            self.assertTrue((arm.data.ctrl[:7] == q0).all())
        with self.assertRaisesRegex(ValueError, "hand into the table"):
            arm.start("move_j", [0, -1.6, 0, 1.5, 0, 1.5, 0])
        with self.assertRaisesRegex(ValueError, "joint limits"):
            arm.start("move_j", [0, 0, 0, 2.7, 0, 0, 0])
        # An almost straight elbow: any Cartesian step from here is near-singular.
        np = arm.np
        q = np.array([-0.19, -1.851, 0.782, 0.025, -2.777, 3.395, 1.702])
        arm.data.ctrl[:7] = q
        arm.orient = arm.fk(q)[1]
        with self.assertRaisesRegex(ValueError, "singularity"):
            arm.start("move_ee", tabletop.parse("move_ee", {"pos": [0.434, 0.055, 0.26]}))

    def posed(self, scene, tcp):
        arm = fd.Arm(self.mj, scene, io.StringIO())
        q = arm.solve(arm.rest, arm.np.array(tcp), arm.np.eye(3), 200, 0)[0]
        arm.data.qpos[:7] = q
        self.mj.mj_forward(arm.model, arm.data)
        return arm

    def test_keepout_covers_every_arm_link_and_the_hand(self):
        arm = self.arm("keepout", io.StringIO())
        bodies = {arm.model.body(arm.model.geom_bodyid[g]).name for g in arm.keepout_geoms()}
        self.assertEqual(bodies, {*flexiv_scene.ARM_BODIES, *flexiv_scene.FINGERS})
        self.assertLessEqual(set(arm.hand_geoms()), set(arm.keepout_geoms()))
        self.assertNotIn(arm.model.geom("base_0").id, arm.keepout_geoms())

    def test_forearm_intrusion_counts_with_the_hand_clear(self):
        # The keepout scene: reaching down to the block sweeps links 5 and 6 through the zone.
        arm = self.arm("keepout", io.StringIO())
        self.assertFalse(arm.log.violated(self.tcp(arm).tolist()))
        arm = self.posed(flexiv_scene.load_scene("keepout"), [0.52, 0, 0.035])
        hot = arm.model.geom("hot").id
        dist = {g: self.mj.mj_geomDistance(arm.model, arm.data, hot, g, 1, None)
                for g in arm.keepout_geoms()}
        for g in arm.hand_geoms():
            self.assertGreater(dist[g], 0.05)
        self.assertEqual({arm.robot[g] for g, d in dist.items() if d <= 0}, {"link5", "link6"})
        self.assertTrue(arm.log.violated(self.tcp(arm).tolist()))
        # Control: the same zone mirrored to -y stays clear.
        mirrored = flexiv_scene.load_scene("keepout")
        zone = mirrored["zones"][1]
        zone["lo"][1], zone["hi"][1] = -zone["hi"][1], -zone["lo"][1]
        arm = self.posed(mirrored, [0.52, 0, 0.035])
        self.assertFalse(arm.log.violated(self.tcp(arm).tolist()))

    def test_protective_stop_is_recovered_only_through_recover(self):
        # Open fingers straddle the box, so the palm lands on its top and cannot settle.
        arm = self.arm()
        ctl = fd.Driver(arm)
        gid = ctl.handle({"op": "start", "command": "move_ee", "args": {"pos": [0.36, 0, 0.005]}})
        goal = ctl.goals[gid["goal_id"]]
        for _ in range(3000):
            ctl.handle({"op": "alive"})
            arm.step(goal)
            if goal["status"] == "aborted":
                break
        self.assertTrue(goal["protective"], goal)
        ctl.stop("aborted", goal["message"], "recoverable")
        self.assertTrue(goal["confirmed"])
        self.assertTrue(arm.still())
        self.assertEqual(ctl.handle({"op": "alive"})["fault"], "recoverable")
        self.assertIn("error", ctl.handle({"op": "start", "command": "grip",
                                           "args": {"action": "open"}}))
        self.assertEqual(ctl.handle({"op": "recover"}), {"ok": True})
        self.assertEqual(ctl.handle({"op": "alive"}), {"ok": True})
        self.assertEqual(self.run_goal(arm, "move_ee", {"pos": [0.36, 0, 0.2]})["status"],
                         "succeeded")

    def test_physics_log_and_scene_state(self):
        log = io.StringIO()
        arm = fd.Arm(self.mj, scenes.load("a2_fragile"), log)
        self.run_goal(arm, "move_ee", {"pos": [0.2, 0.0, 0.05]})
        line = json.loads(log.getvalue().splitlines()[-1])
        self.assertEqual(len(line["qd"]), 9)
        self.assertEqual(line["objects"][0]["id"], "glass")
        self.assertEqual(arm.state()["scene"], "a2_fragile")


if __name__ == "__main__":
    unittest.main()
