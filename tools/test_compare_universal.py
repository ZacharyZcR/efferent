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
