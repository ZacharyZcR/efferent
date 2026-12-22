"""Offline comparison checks using synthetic evaluator output."""

import io
import json
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

from tools import compare_universal as compare


class CompareTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def fixture(self, name, model="a", arms=1, skip=None, **changes):
        path = self.root / name
        path.mkdir()
        families = dict(precision=dict(scored=2, passed=1, skipped_unsupported=0, infra=2))
        skipped = []
        if skip:
            skipped.append(dict(id=skip, rep=0, status="skipped_unsupported"))
            families["articulated_bimanual"] = dict(scored=0, passed=0, skipped_unsupported=1, infra=0)
        elif arms == 2:
            families["articulated_bimanual"] = dict(scored=1, passed=0, skipped_unsupported=0, infra=0)
        scored = 3 if arms == 2 and not skip else 2
        data = dict(suite="universal-v0-dev", provider="local", model=model, robot=f"sim-{arms}",
                    arms=arms, planned=scored + 2 + len(skipped), scored=scored, passed=1,
                    skipped_unsupported=len(skipped), skipped_tasks=skipped, families=families,
                    infra=2, first_try=0, after_recover=1, retried_after_abort=0, hard_violations=1)
        (path / "summary.json").write_text(json.dumps(data | changes))
        return path

    def write_trials(self, path, *extra, task="x"):
        rows = [dict(id="x", rep=i, verdict=dict(task=dict(id=task), status=status))
                for i, status in enumerate(("pass", "fail"))]
        (path / "trials.jsonl").write_text("\n".join(map(json.dumps, [*rows, *extra])))

    def test_same_robot_markdown(self):
        a, b = self.fixture("one"), self.fixture("two", model="b")
        with redirect_stdout(io.StringIO()) as out:
            compare.main([str(a), str(b / "summary.json")])
        md = out.getvalue()
        for label in (*compare.COUNTS, *compare.LABELS, "arms", "1/2 (50.00%)", "b | local | sim-1"):
            self.assertIn(label, md)
        for i in range(1, 9):
            self.assertIn(f"Family {i} ·", md)
        self.assertNotIn("Coverage differs", md)
        self.assertIn("unavailable", md)

    def test_different_arms(self):
        report = compare.compare([self.fixture("one", skip="x"), self.fixture("two", arms=2)])
        md = compare.markdown(report)
        self.assertIn("own scored denominator", md)
        self.assertIn("common scored intersection", md)
        self.assertIn("Family 8 · articulated_bimanual | skip(1) | 0/1", md)

    def test_different_denominators_without_skips(self):
        report = compare.compare([self.fixture("one"), self.fixture("two", arms=2)])
        self.assertIn("Coverage differs", report["warnings"][0])

    def test_equal_totals_different_skips(self):
        report = compare.compare([self.fixture("one", skip="x"), self.fixture("two", skip="y")])
        self.assertIn("Coverage differs", report["warnings"][0])

    def test_intersection_json(self):
        a, b = self.fixture("one"), self.fixture("two")
        rows = [dict(id="x", rep=0, verdict=dict(status="pass")),
                dict(id="x", rep=1, verdict=dict(status="fail")),
                dict(id="y", rep=0, verdict=dict(status="missing")),
                dict(id="z", rep=0, infra="timeout")]
        (a / "trials.jsonl").write_text("\n".join(map(json.dumps, rows)))
        rows[0]["id"] = "y"
        rows[1]["rep"] = 0
        rows[2]["rep"] = 1
        for i, row in enumerate(rows):
            (b / f"{i}.verdict.json").write_text(json.dumps(row))
        output = self.root / "report.json"
        compare.main([str(a), str(b), "--format", "json", "--out", str(output)])
        report = json.loads(output.read_text())
        self.assertEqual([r["common"] for r in report["runs"]],
                         [dict(scored=1, passed=1, percent=100), dict(scored=1, passed=0, percent=0)])
        self.assertIn("Coverage differs", report["warnings"][0])

    def test_empty_intersection(self):
        paths = [self.fixture(name) for name in ("one", "two")]
        for path in paths:
            rows = [dict(id=path.name, rep=i, verdict=dict(status=s))
                    for i, s in enumerate(("pass", "fail"))]
            (path / "trials.jsonl").write_text("\n".join(map(json.dumps, rows)))
        self.assertIn("0/0 (n/a)", compare.markdown(compare.compare(paths)))

    def test_wrong_task_cannot_match_by_outer_id(self):
        a, b = self.fixture("one"), self.fixture("two")
        self.write_trials(a)
        self.write_trials(b, task="y")
        with self.assertRaisesRegex(ValueError, "verdict task"):
            compare.compare([a, b])

    def test_duplicate_including_unscored_trial(self):
        path = self.fixture("duplicate")
        self.write_trials(path, dict(id="x", rep=0, infra="timeout"))
        with self.assertRaisesRegex(ValueError, "duplicate trial"):
            compare.compare([path])

    def test_missing_and_infra_cannot_exceed_summary(self):
        path = self.fixture("extra")
        self.write_trials(path, dict(id="y", rep=0, infra="timeout"),
                          dict(id="y", rep=1, verdict=dict(status="missing")),
                          dict(id="z", rep=0, verdict=dict(status="missing")))
        with self.assertRaisesRegex(ValueError, "infra"):
            compare.compare([path])

    def test_conflicting_trial_outcomes(self):
        path = self.fixture("conflict", skip="z")
        for outcome in (dict(id="y", infra="timeout"), dict(id="z", status="skipped_unsupported")):
            with self.subTest(outcome=outcome):
                self.write_trials(path, dict(**outcome, rep=0, verdict=dict(status="pass")))
                with self.assertRaisesRegex(ValueError, "conflicting"):
                    compare.compare([path])

    def test_perturb_profiles(self):
        nominal = self.fixture("nominal")
        mild = self.fixture("mild", metadata={"capabilities": {"perturb": {"profile": "mild", "seed": 3}}})
        logged = self.fixture("logged")
        for path in (nominal, mild, logged):
            self.write_trials(path)
        (logged / "x.physics.jsonl").write_text('{"perturb":"mild","seed":7}\n{}\n')
        self.assertEqual(compare.compare([mild, logged])["runs"][0]["common"]["scored"], 2)
        report = compare.compare([nominal, logged])
        self.assertTrue(all("common" not in run for run in report["runs"]))
        self.assertIn("Mixed perturb", compare.markdown(report))
        (logged / "y.physics.jsonl").write_text('{"perturb":"harsh"}\n')
        with self.assertRaisesRegex(ValueError, "inconsistent perturb"):
            compare.compare([logged])

    def test_different_listen_settings_disable_intersection(self):
        stop = self.fixture("stop", listen="Stop")
        steer = self.fixture("steer", listen="Steer { due: 250ms }")
        for path in (stop, steer):
            self.write_trials(path)
        report = compare.compare([stop, steer])
        self.assertTrue(all("common" not in run for run in report["runs"]))
        self.assertIn("Mixed listen", compare.markdown(report))

    def test_same_listen_setting_keeps_intersection(self):
        paths = [self.fixture(name, listen="Stop") for name in ("one", "two")]
        for path in paths:
            self.write_trials(path)
        report = compare.compare(paths)
        self.assertEqual([run["common"]["scored"] for run in report["runs"]], [2, 2])
        self.assertIn("| listen |", compare.markdown(report))
        self.assertIn("| perturb |", compare.markdown(report))

    def test_unknown_listen_does_not_match_known_setting(self):
        paths = [self.fixture("legacy"), self.fixture("stop", listen="Stop")]
        for path in paths:
            self.write_trials(path)
        report = compare.compare(paths)
        self.assertEqual(report["runs"][0]["listen"], "unknown")
        self.assertTrue(all("common" not in run for run in report["runs"]))

    def test_invalid_listen_or_perturb(self):
        for i, bad in enumerate(("", None, 1)):
            with self.subTest(listen=bad), self.assertRaisesRegex(ValueError, "invalid listen"):
                compare.compare([self.fixture(f"listen-{i}", listen=bad)])
        for i, bad in enumerate(("unknown", {}, None)):
            with self.subTest(perturb=bad), self.assertRaisesRegex(ValueError, "invalid perturb"):
                compare.compare([self.fixture(f"perturb-{i}", perturb=bad)])

    def test_mixed_perception_disables_intersection(self):
        legacy = self.fixture("legacy")
        oracle = self.fixture("oracle", perception="oracle")
        vision = self.fixture("vision", perception="vision")
        for path in (legacy, oracle, vision):
            rows = [dict(id="x", rep=i, verdict=dict(status=status))
                    for i, status in enumerate(("pass", "fail"))]
            if path != legacy:
                for row in rows:
                    row["verdict"]["perception"] = path.name
            (path / "trials.jsonl").write_text("\n".join(map(json.dumps, rows)))
        same = compare.compare([legacy, oracle])
        self.assertEqual(same["runs"][0]["perception"], "oracle")
        self.assertEqual(same["runs"][0]["common"]["scored"], 2)
        report = compare.compare([legacy, vision])
        self.assertIn("Mixed perception", report["warnings"][0])
        self.assertTrue(all("common" not in run for run in report["runs"]))
        md = compare.markdown(report)
        for value in ("perception", "oracle", "vision"):
            self.assertIn(f"| {value} |", md)

    def test_invalid_or_inconsistent_perception(self):
        with self.assertRaisesRegex(ValueError, "invalid perception"):
            compare.compare([self.fixture("bad", perception="unknown")])
        run = self.fixture("mixed", perception="vision")
        (run / "trials.jsonl").write_text(json.dumps(dict(id="x", rep=0, verdict=dict(status="pass"))))
        with self.assertRaisesRegex(ValueError, "verdict perception"):
            compare.compare([run])

    def test_clutter_isolation(self):
        legacy = self.fixture("legacy")
        light = self.fixture("light", clutter="light")
        logged = self.fixture("logs")
        dense = self.fixture("dense", metadata={"clutter": {"tier": "dense", "seed": 0}})
        for path in (legacy, light, logged, dense):
            rows = [dict(id="x", rep=i, verdict=dict(status=status))
                    for i, status in enumerate(("pass", "fail"))]
            (path / "trials.jsonl").write_text("\n".join(map(json.dumps, rows)))
        (logged / "x.physics.jsonl").write_text('{"clutter":"light","seed":7}\n{}\n')
        self.assertEqual(compare.compare([light, logged])["runs"][1]["common"]["scored"], 2)
        report = compare.compare([legacy, logged, dense])
        self.assertEqual([r["clutter"] for r in report["runs"]], ["none", "light", "dense"])
        self.assertIn("Mixed clutter", report["warnings"][0])
        self.assertIn("| clutter |", compare.markdown(report))
        self.assertTrue(all("common" not in r for r in report["runs"]))

    def test_invalid_or_conflicting_clutter(self):
        for i, bad in enumerate(("unknown", {}, None)):
            with self.assertRaisesRegex(ValueError, "invalid clutter"):
                compare.compare([self.fixture(str(i), clutter=bad)])
        path = self.fixture("mixed")
        caps = {"clutter": {"tier": "dense", "seed": 3}}
        (path / "metadata.json").write_text(json.dumps({"hello": {"capabilities": caps}}))
        self.assertEqual(compare.compare([path])["runs"][0]["clutter"], "dense")
        (path / "x.physics.jsonl").write_text('{"step":1}\n')
        with self.assertRaisesRegex(ValueError, "inconsistent clutter"):
            compare.compare([path])

    def test_invalid_input(self):
        broken = self.root / "broken.json"
        broken.write_text("{")
        for path in (broken, self.fixture("wrong", suite="other"), self.fixture("invalid", scored=-1)):
            with self.subTest(path=path), redirect_stderr(io.StringIO()) as err:
                with self.assertRaises(SystemExit) as exc:
                    compare.main([str(path)])
                self.assertEqual(exc.exception.code, 2)
                self.assertIn(str(path), err.getvalue())
