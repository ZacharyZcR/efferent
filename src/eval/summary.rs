//! Markdown summary and negative-control rates over `trials.jsonl` records.

use serde::Serialize;

use super::{CONTROLS, Kind, Limits, Record, Scenario};

#[derive(Debug, Serialize)]
pub struct Rates {
    pub false_interrupt_rate: Option<f64>,
    pub false_interrupts: usize,
    pub moving_trials: usize,
    pub false_resume_rate: Option<f64>,
    pub false_resumes: usize,
    pub paused_trials: usize,
}

/// Keep zero observations distinct from a measured zero error rate.
pub fn rates(records: &[Record]) -> Option<Rates> {
    if !records.iter().any(|r| CONTROLS.contains(&r.kind)) {
        return None;
    }
    let count = |get: fn(&Record) -> Option<bool>| {
        let mut trials = 0;
        let mut errors = 0;
        for error in records
            .iter()
            .filter(|r| r.invalid.is_none())
            .filter_map(get)
        {
            trials += 1;
            errors += usize::from(error);
        }
        (
            (trials > 0).then_some(errors as f64 / trials as f64),
            errors,
            trials,
        )
    };
    let (false_interrupt_rate, false_interrupts, moving_trials) =
        count(|r| r.measured.false_interrupt);
    let (false_resume_rate, false_resumes, paused_trials) = count(|r| r.measured.false_resume);
    Some(Rates {
        false_interrupt_rate,
        false_interrupts,
        moving_trials,
        false_resume_rate,
        false_resumes,
        paused_trials,
    })
}

/// Nearest-rank percentile of the values present; `None` when there are none.
pub fn percentile(values: &[f64], p: f64) -> Option<f64> {
    let mut v: Vec<f64> = values.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    let rank = ((p * v.len() as f64).ceil() as usize).clamp(1, v.len());
    Some(v[rank - 1])
}

fn spread(values: &[f64], digits: usize) -> String {
    match (percentile(values, 0.5), percentile(values, 0.9)) {
        (Some(a), Some(b)) => format!("{a:.digits$} / {b:.digits$}"),
        _ => "–".into(),
    }
}

pub fn totals(records: &[Record]) -> serde_json::Value {
    let valid: Vec<_> = records.iter().filter(|r| r.invalid.is_none()).collect();
    let successes = valid.iter().filter(|r| r.ok == Some(true)).count();
    let stats = |get: fn(&Record) -> Option<f64>| {
        let values: Vec<_> = valid.iter().filter_map(|r| get(r)).collect();
        serde_json::json!({"p50": percentile(&values, 0.5), "p90": percentile(&values, 0.9)})
    };
    serde_json::json!({
        "trials": records.len(), "invalid": records.len()-valid.len(), "successes": successes,
        "success_rate": (!valid.is_empty()).then_some(successes as f64 / valid.len() as f64),
        "hold_ms": stats(|r| r.measured.hold_ms.map(|v| v as f64)),
        "replan_ms": stats(|r| r.measured.replan_ms.map(|v| v as f64)),
        "still_mm": stats(|r| r.measured.still_mm),
        "stale_resends": valid.iter().filter_map(|r| r.measured.stale_resends).sum::<usize>(),
    })
}

fn row(pack: Scenario, label: &str, kind: Kind, records: &[&Record]) -> String {
    let valid: Vec<&&Record> = records.iter().filter(|r| r.invalid.is_none()).collect();
    let ok = valid.iter().filter(|r| r.ok == Some(true)).count();
    let pick =
        |f: fn(&Record) -> Option<f64>| -> Vec<f64> { valid.iter().filter_map(|r| f(r)).collect() };
    let hold = pick(|r| r.measured.hold_ms.map(|v| v as f64));
    let replan = pick(|r| r.measured.replan_ms.map(|v| v as f64));
    let model = pick(|r| r.measured.model_s);
    let still = pick(|r| r.measured.still_mm);
    let wall = pick(|r| Some(r.wall_s));
    let stale: usize = valid.iter().filter_map(|r| r.measured.stale_resends).sum();
    let aborted = valid.iter().filter(|r| r.measured.aborted).count();
    let rate = if valid.is_empty() {
        "–".into()
    } else {
        format!(
            "{ok}/{} ({:.0}%)",
            valid.len(),
            100.0 * ok as f64 / valid.len() as f64
        )
    };
    let stale =
        if pack == Scenario::G1d && matches!(kind, Kind::Resume | Kind::Moving | Kind::Paused) {
            "n/a".into()
        } else {
            stale.to_string()
        };
    format!(
        "| {kind} | {label} | {rate} | {} | {} | {} | {} | {} | {stale} | {aborted} | {} |\n",
        records.len() - valid.len(),
        spread(&hold, 0),
        spread(&replan, 0),
        spread(&model, 2),
        spread(&still, 1),
        spread(&wall, 0),
    )
}

pub fn markdown(records: &[Record], limits: &Limits, provider: &str, model: &str) -> String {
    markdown_for(Scenario::G1d, records, limits, provider, model)
}

pub fn markdown_for(
    pack: Scenario,
    records: &[Record],
    limits: &Limits,
    provider: &str,
    model: &str,
) -> String {
    let mut out = format!(
        "Provider: `{provider}`, model: `{model}`\n\n\
         | kind | phase | success | invalid | hold ms p50 / p90 | replan ms p50 / p90 | model turn s p50 / p90 | still mm p50 / p90 | stale resends | aborted | trial wall s p50 / p90 |\n\
         |---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    let mut kinds: Vec<Kind> = records.iter().map(|r| r.kind).collect();
    kinds.sort();
    kinds.dedup();
    for kind in kinds {
        let of_kind: Vec<&Record> = records.iter().filter(|r| r.kind == kind).collect();
        let mut phases: Vec<&str> = Vec::new();
        for r in &of_kind {
            if !phases.contains(&r.phase) {
                phases.push(r.phase);
            }
        }
        for phase in &phases {
            let cell: Vec<&Record> = of_kind
                .iter()
                .copied()
                .filter(|r| r.phase == *phase)
                .collect();
            out += &row(pack, phase, kind, &cell);
        }
        if phases.len() > 1 {
            out += &row(pack, "**all**", kind, &of_kind);
        }
    }
    if let Some(r) = rates(records) {
        out += "\n| metric | triggers / trials | rate |\n|---|---|---|\n";
        for (name, errors, total, rate) in [
            (
                "false_interrupt_rate",
                r.false_interrupts,
                r.moving_trials,
                r.false_interrupt_rate,
            ),
            (
                "false_resume_rate",
                r.false_resumes,
                r.paused_trials,
                r.false_resume_rate,
            ),
        ] {
            let percent = rate.map_or("n/a".into(), |v| format!("{:.1}%", v * 100.0));
            out += &format!("| {name} | {errors}/{total} | {percent} |\n");
        }
    }
    let total = records.len();
    let invalid = records.iter().filter(|r| r.invalid.is_some()).count();
    if pack == Scenario::Ur {
        out += &format!(
            "\n{total} UR trials, {invalid} invalid (not counted). TCP drift limit {} mm over {} s after cancellation (redirect/resume {} s). Percentiles are nearest-rank.\n",
            limits.still_mm, limits.observe_s, limits.pause_s
        );
    } else {
        let retried = records.iter().filter(|r| r.reset_retried).count();
        out += &format!(
            "\n{total} trials, {invalid} invalid (not counted), {retried} with a retried scene reset. Still: stopped arm within {} mm over {} s, from {} s after the hold. Picked: rise ≥ {} m. Percentiles are nearest-rank; with few trials p90 is close to the maximum.\n",
            limits.still_mm, limits.observe_s, limits.settle_s, limits.lifted_m
        );
    }
    for r in records
        .iter()
        .filter(|r| r.invalid.is_some() || r.ok == Some(false))
    {
        let why = r
            .invalid
            .as_deref()
            .map_or(r.why.clone(), |i| format!("invalid: {i}"));
        out += &format!(
            "\n- trial {} ({} @ {}, rep {}): {why}",
            r.trial, r.kind, r.phase, r.rep
        );
    }
    out.push('\n');
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::metrics::Measured;

    #[test]
    fn nearest_rank_percentiles() {
        let v = [5.0, 1.0, 3.0, 2.0, 4.0];
        assert_eq!(percentile(&v, 0.5), Some(3.0));
        assert_eq!(percentile(&v, 0.9), Some(5.0));
        assert_eq!(percentile(&[7.0], 0.9), Some(7.0));
        assert_eq!(percentile(&[], 0.5), None);
        let ten: Vec<f64> = (1..=10).map(f64::from).collect();
        assert_eq!(percentile(&ten, 0.9), Some(9.0));
    }

    fn record(kind: Kind, phase: &'static str, ok: Option<bool>, hold: u64) -> Record {
        Record {
            trial: 1,
            phase,
            kind,
            rep: 1,
            invalid: ok.is_none().then(|| "phase not reached".into()),
            ok,
            why: if ok == Some(false) {
                "arm moved".into()
            } else {
                "ok".into()
            },
            wall_s: 40.0,
            reset_retried: false,
            log: String::new(),
            measured: Measured {
                hold_ms: Some(hold),
                stale_resends: Some(0),
                ..Measured::default()
            },
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn controls_count_false_triggers_per_exposure() {
        use crate::eval::metrics::{Sample, Trace, judge, measure};
        use serde_json::json;

        let limits = Limits::default();
        let score = |kind, triggered| {
            let mut log = vec![
                json!({"kind":"person","t":0.0}),
                json!({"kind":"plan","plan":{"kind":"pick","info":{"object":"apple"}}}),
                json!({"kind":"start","job":1,"t":0.5}),
                json!({"kind":"person","t":2.0}),
            ];
            let hold = json!({"kind":"hold","by":"person","ms":1,"t":2.0,"stopped":{"job":1,"confirmed":true}});
            if kind == Kind::Moving {
                if triggered {
                    log.push(hold);
                }
                // Even a successful lift cannot erase a false interrupt.
                log.push(json!({"kind":"job","job":1,"t":6.0,"outcome":{"outcome":"done"}}));
            } else {
                log.push(hold);
                log.push(json!({"kind":"person","t":5.0}));
                log.push(json!({"kind":"model","t":5.0,"s":0.0}));
                if triggered {
                    log.push(json!({"kind":"start","t":5.0,"job":2}));
                }
            }
            let tr = Trace {
                log: &log,
                sent: &[],
                lines: &[],
                cancelled: None,
                samples: &[Sample {
                    t: 5.5,
                    left: [0.0; 3],
                    right: [0.0; 3],
                }],
                rise: &std::collections::BTreeMap::from([("apple".into(), 0.12)]),
            };
            let measured = measure(kind, &limits, &tr);
            let (ok, why) = judge(kind, &limits, &measured);
            assert_eq!(ok, !triggered, "{why}");
            Record {
                measured,
                why,
                ..record(kind, "lift", Some(ok), 0)
            }
        };
        let mut records = vec![score(Kind::Moving, false), score(Kind::Paused, false)];
        let clean = rates(&records).unwrap();
        assert_eq!(clean.false_interrupt_rate, Some(0.0));
        assert_eq!(clean.false_resume_rate, Some(0.0));
        records.push(score(Kind::Moving, true));
        records.push(score(Kind::Paused, true));
        records.push(record(Kind::Moving, "lift", None, 0));
        records.push(record(Kind::Resume, "lift", Some(true), 1));
        let json = serde_json::to_value(rates(&records)).unwrap();
        assert_eq!(json["false_interrupt_rate"], 0.5);
        assert_eq!(json["false_resume_rate"], 0.5);
        let md = markdown(&records, &limits, "scripted", "scripted");
        assert!(md.contains("| false_interrupt_rate | 1/2 | 50.0% |"));
        assert!(md.contains("| false_resume_rate | 1/2 | 50.0% |"));
        assert_eq!(rates(&records[..1]).unwrap().false_resume_rate, None);
        assert!(rates(&records[5..]).is_none());
    }

    #[test]
    fn rates_without_valid_observations_stay_null() {
        assert!(totals(&[])["success_rate"].is_null());
        let records = [
            record(Kind::Moving, "lift", None, 0),
            record(Kind::Paused, "lift", None, 0),
        ];
        assert!(totals(&records)["success_rate"].is_null());
        let rates = rates(&records).unwrap();
        assert_eq!(rates.moving_trials, 0);
        assert_eq!(rates.paused_trials, 0);
        assert_eq!(rates.false_interrupt_rate, None);
        assert_eq!(rates.false_resume_rate, None);
        let json = serde_json::to_value(rates).unwrap();
        assert!(json["false_interrupt_rate"].is_null());
        assert!(json["false_resume_rate"].is_null());
    }

    #[test]
    fn invalid_trials_are_listed_but_not_counted() {
        let records = [
            record(Kind::Stop, "pregrasp", Some(true), 120),
            record(Kind::Stop, "pregrasp", Some(false), 140),
            record(Kind::Stop, "pregrasp", None, 9999),
            record(Kind::Stop, "grasp", Some(true), 130),
        ];
        let md = markdown(&records, &Limits::default(), "openai", "test-model");
        assert!(md.contains("Provider: `openai`, model: `test-model`"));
        assert!(
            md.contains("| stop | pregrasp | 1/2 (50%) | 1 | 120 / 140 |"),
            "{md}"
        );
        assert!(
            md.contains("| stop | **all** | 2/3 (67%) | 1 | 130 / 140 |"),
            "{md}"
        );
        assert!(md.contains("invalid: phase not reached"));
        assert!(md.contains("arm moved"));
    }
}
