# Rejudge saved benchmark evidence

`efferent-rejudge` reruns the current deterministic scorer over an existing
Universal or Room Tidy run. It does not call a model, start a robot driver or
advance a simulator. Use it when developing scoring rules, checking a reported
result or reviewing a scoring change against previously recorded evidence.

```sh
cargo run --bin efferent-rejudge -- runs/universal --out runs/universal-rejudged
cargo run --bin efferent-rejudge -- runs/room-tidy --out runs/room-tidy-rejudged
```

The input must contain `summary.json`, `trials.jsonl`, and the original
`<task>-<rep>.audit.jsonl` and `<task>-<rep>.physics.jsonl` for every scored
trial. The suite is inferred from `summary.json`; currently only
`universal-v0-dev` and `room-tidy-v0-dev` are supported. Use the same evidence
with different scorer revisions to review scoring changes without paying for
another model run or replaying every robot motion.

## Recorded evidence compatibility

Admission is structural, not based on a package version or the unchanged `v0-dev`
suite name. It does not migrate a log, substitute current scene geometry, or
infer a missing transform. The original judge rules and frame order are unchanged.

| Evidence | Accepted inputs |
| --- | --- |
| Universal, including pre-v0.15 | Complete audit and physics records understood by the current task's existing scorer, with matching scene/perception and consistent lane metadata. Missing legacy perception means `oracle`; missing legacy profile metadata is accepted. |
| Room Tidy | Complete records with an explicit `nominal`, `mild`, or `harsh` profile. Every recorded audit state must contain one `desk_drawer` with its recorded axis, finite `q`, dynamic `open_q`/`closed_q`, handle position, and ordered interior bounds. Both kinematic and dynamic base logs are supported. |
| Older Room Tidy without those drawer fields, unlabeled Room Tidy, unknown profiles | Rejected before any output directory is created. Regenerate evidence; do not add today's constants to a historical log. A pre-v0.15 run is not accepted merely because its suite name matches. |
| `sim2real`, either suite | Rejected for rescoring: audit observations can use odometry-estimate coordinates while physics uses simulator truth. These logs do not supply the aligned judge input contract needed here. No transform is guessed and no threshold is relaxed. |

A changed drawer travel limit is not itself an error: admission reads the recorded
limits and geometry rather than comparing them to current simulator constants.
A matching profile label alone is not a proof of coordinate-frame alignment.
These restrictions apply to rescored trials; original infrastructure/missing/skip
rows remain unscored and retain their reasons, without opening their evidence.
Other malformed or incomplete evidence is still rejected by the existing scorer.

## Output and interpretation

`--out` must name a new directory. The original run is never modified, and an
existing output directory is never overwritten. The command writes:

- `trials.jsonl` and one `<task>-<rep>.verdict.json` per trial;
- a rebuilt `summary.json`, retaining the run's model/provider and perception
  metadata, with the source directory and scorer package version recorded;
- `report.json`, listing before/after statuses and counts of rescored, preserved
  and changed trials.

Task definitions and rules come from the running binary, not the previous
verdict. A stale `pass` cannot substitute for missing or damaged evidence.
Unsupported trials, infrastructure errors and original `missing` verdicts keep
their original outcomes and are marked `rescored: false`; this command does not retry them. `changed` describes
status changes, not every change to a rule measurement or telemetry field.

A successful exit means the rejudging operation completed, **not** that all
trials passed. Inspect the new summary and report. Invalid input or unavailable
required evidence returns an error rather than publishing a completed summary.

The output references the original evidence instead of duplicating potentially
large physics logs. Retain that original directory. The package version does not identify unreleased
local changes; keep the scorer revision or patch alongside comparisons.
The output is a derived
score report, not a self-contained evidence bundle or a fresh simulator run.
Rejudging also does not validate a new motion controller, model or simulator
version: those changes still require new runs.

## Checks

```sh
cargo test eval::rejudge
cargo test --test benchmark_rejudge_cli
```

These tests use small synthetic evidence fixtures and need no simulator or
model credentials. Real-MuJoCo replay checks should additionally compare all new
verdicts with the original verdicts when the scorer has not changed. Do not
interpret synthetic test passes as physical-hardware validation.
