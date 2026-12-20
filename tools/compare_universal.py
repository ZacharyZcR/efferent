"""Compare universal-v0-dev runs offline."""

import argparse
import json
from pathlib import Path

SUITE = "universal-v0-dev"
FAMILIES = ("precision", "fragile", "interrupt", "dynamic", "impact",
            "fault_reflex", "safety_boundaries", "articulated_bimanual")
TIERS = ("first_try", "after_recover", "retried_after_abort")
COUNTS = ("scored", "skipped_unsupported", "infra", "passed", *TIERS, "hard_violations")
LABELS = ("model", "provider", "robot")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def trial_key(row):
    task, rep = row["id"], row["rep"]
    require(isinstance(task, str) and task and type(rep) is int and rep >= 0, "invalid id or rep")
    return task, rep


def validate(score, fields):
    for field in fields:
        require(type(score[field]) is int and score[field] >= 0, f"invalid {field}")
    require(score["passed"] <= score["scored"], "passed exceeds scored")


def summary(data):
    require(isinstance(data, dict), "expected summary object")
    require(data["suite"] == SUITE, f"expected suite {SUITE}")
    perception = data.get("perception", "oracle")
    require(perception in ("oracle", "vision"), "invalid perception")
    for field in LABELS:
        require(isinstance(data[field], str) and data[field].strip(), f"invalid {field}")
    require(type(data["arms"]) is int and data["arms"] in (1, 2), "invalid arms")
    validate(data, (*COUNTS, "planned"))
    require(sum(data[t] for t in TIERS) == data["passed"], "inconsistent pass tiers")
    require(data["hard_violations"] <= data["scored"], "invalid hard_violations")
    planned = data["scored"] + data["skipped_unsupported"] + data["infra"]
    require(data["planned"] == planned, "inconsistent planned count")
    require(isinstance(data["skipped_tasks"], list), "invalid skipped_tasks")
    skipped = {trial_key(row) for row in data["skipped_tasks"]}
    require(len(skipped) == len(data["skipped_tasks"]) == data["skipped_unsupported"],
            "inconsistent skipped_tasks")
    families = data["families"]
    require(isinstance(families, dict) and families.keys() <= set(FAMILIES), "invalid families")
    fields = ("passed", "scored", "skipped_unsupported", "infra")
    for score in families.values():
        validate(score, fields)
    for field in fields:
        require(sum(s[field] for s in families.values()) == data[field], f"family {field} mismatch")
    run = {k: data[k] for k in (*LABELS, "arms", *COUNTS)}
    run["perception"] = perception
    run["families"] = {
        name: {k: families.get(name, {}).get(k, 0) for k in fields} for name in FAMILIES
    }
    return run, skipped


def trial_rows(directory):
    log = directory / "trials.jsonl"
    if log.is_file():
        return [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines() if line.strip()]
    files = sorted(directory.glob("*.verdict.json"))
    if files:
        return [json.loads(path.read_text(encoding="utf-8")) for path in files]


def scored_trials(rows, run, skipped):
    if rows is None:
        return None
    seen, scores = set(), {}
    for row in rows:
        key = trial_key(row)
        require(key not in seen, f"duplicate trial {key}")
        seen.add(key)
        if row.get("status") == "skipped_unsupported":
            require(key in skipped, f"unexpected skip {key}")
            continue
        require(key not in skipped, f"expected skip {key}")
        if "infra" in row:
            continue
        verdict = row["verdict"]
        require(verdict.get("perception", "oracle") == run["perception"],
                f"verdict perception disagrees with summary for {key}")
        status = verdict["status"]
        require(status in ("pass", "fail", "missing"), f"invalid verdict {key}")
        if status != "missing":
            scores[key] = status == "pass"
    require(len(scores) == run["scored"] and sum(scores.values()) == run["passed"],
            "trial results disagree with summary")
    return scores


def percent(passed, scored):
    return round(100 * passed / scored, 2) if scored else None


def compare(paths):
    runs, trials, coverage = [], [], set()
    for path in paths:
        path = path / "summary.json" if path.is_dir() else path
        try:
            run, skipped = summary(json.loads(path.read_text(encoding="utf-8")))
            trials.append(scored_trials(trial_rows(path.parent), run, skipped))
        except (ValueError, KeyError, TypeError, AttributeError, OSError) as exc:
            raise ValueError(f"{path}: {exc}") from exc
        coverage.add((run["scored"], frozenset(skipped)))
        run["percent"] = percent(run["passed"], run["scored"])
        runs.append(run)

    warnings = []
    if len({r["perception"] for r in runs}) > 1:
        warnings.append("Mixed perception modes (oracle and vision). Results are not comparable. "
                        "Common scored intersection disabled. Compare each mode separately.")
        return dict(suite=SUITE, runs=runs, warnings=warnings)
    available = [set(t) for t in trials if t is not None]
    if len(coverage) > 1 or any(keys != available[0] for keys in available):
        warnings.append("Coverage differs (scored totals, skipped_unsupported or scored trials). "
                        "Use each run's own scored denominator. Do not rank partial against full "
                        "runs by overall rate. Compare only the common scored intersection.")
    if len(available) == len(runs):
        common = set.intersection(*available)
        for run, scores in zip(runs, trials):
            passed = sum(scores[key] for key in common)
            run["common"] = dict(passed=passed, scored=len(common), percent=percent(passed, len(common)))
    else:
        warnings.append("Common scored intersection unavailable without trial data for every run. "
                        "Equal counts alone do not establish equal coverage.")
    return dict(suite=SUITE, runs=runs, warnings=warnings)


def rate(score):
    value = score["percent"]
    pct = "n/a" if value is None else f"{value:.2f}%"
    return f"{score['passed']}/{score['scored']} ({pct})"


def cell(score):
    if not score["scored"]:
        return f"skip({score['skipped_unsupported']})"
    return f"{score['passed']}/{score['scored']}"


def table(headers, rows):
    def line(values):
        return "| " + " | ".join(" ".join(str(v).splitlines()).replace("|", r"\|") for v in values) + " |"

    return "\n".join([line(headers), line(["---"] * len(headers)), *map(line, rows)])


def markdown(report):
    runs = report["runs"]
    fields = (*LABELS, "perception", "arms", "scored", "skipped_unsupported", "infra")
    headers = ["Run", *fields, "passed / scored (%)", *TIERS, "hard_violations"]
    rows = [[i, *(r[k] for k in fields), rate(r), *(r[k] for k in TIERS), r["hard_violations"]]
            for i, r in enumerate(runs, 1)]
    if "common" in runs[0]:
        headers.append("Common scored intersection")
        for row, run in zip(rows, runs):
            row.append(rate(run["common"]))
    matrix = [[f"Family {i} · {name}", *(cell(r["families"][name]) for r in runs)]
              for i, name in enumerate(FAMILIES, 1)]
    return "\n\n".join([
        f"## {SUITE}", table(headers, rows),
        *(f"> **Note** {warning}" for warning in report["warnings"]),
        table(["Family", *(f"Run {i}" for i in range(1, len(runs) + 1))], matrix),
        "skip(N) means zero scored, with N unsupported trials.",
    ])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    try:
        report = compare(args.runs)
        output = json.dumps(report, indent=2) if args.format == "json" else markdown(report)
        if args.out:
            args.out.write_text(output + "\n", encoding="utf-8")
        else:
            print(output)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
