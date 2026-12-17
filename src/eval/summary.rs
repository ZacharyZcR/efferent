//! The markdown table over `trials.jsonl` records.

use super::{Kind, Limits, Record};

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

fn row(label: &str, kind: Kind, records: &[&Record]) -> String {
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
    let stale = if kind == Kind::Resume {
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
            out += &row(phase, kind, &cell);
        }
        if phases.len() > 1 {
            out += &row("**all**", kind, &of_kind);
        }
    }
    let total = records.len();
    let invalid = records.iter().filter(|r| r.invalid.is_some()).count();
    let retried = records.iter().filter(|r| r.reset_retried).count();
    out += &format!(
        "\n{total} trials, {invalid} invalid (not counted), {retried} with a retried scene reset. Still: stopped arm within {} mm over {} s, from {} s after the hold. Picked: rise ≥ {} m. Percentiles are nearest-rank; with few trials p90 is close to the maximum.\n",
        limits.still_mm, limits.observe_s, limits.settle_s, limits.lifted_m
    );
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
