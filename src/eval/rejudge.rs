//! Offline scoring of completed Universal and RoomTidy runs. Only the original
//! run owns the evidence; the output contains verdicts and a status diff.

use super::{room_tidy, tabletop::Status, universal, universal::runner::Score};
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap, HashSet},
    fs::{self, File},
    io::{BufRead, BufReader, Read, Seek, Write},
    path::Path,
};

mod compatibility;

#[cfg(test)]
mod tests;

fn read(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn json_lines(path: &Path) -> Result<Vec<Value>, String> {
    let text = read(path)?;
    if !text.is_empty() && !text.ends_with('\n') {
        return Err(format!("{}: unterminated last record", path.display()));
    }
    text.lines()
        .enumerate()
        .map(|(i, line)| {
            serde_json::from_str(line).map_err(|e| format!("{}:{}: {e}", path.display(), i + 1))
        })
        .collect()
}

fn write_json(path: &Path, value: &Value) -> Result<(), String> {
    let bytes = serde_json::to_vec_pretty(value).map_err(|e| e.to_string())?;
    fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))
}

// The drivers may record the lane only in hello capabilities or physics frame one.
fn lane(summary: &mut Value, source: &Value) -> Result<(), String> {
    for key in ["metadata", "meta", "hello", "capabilities"] {
        if source[key].is_object() {
            lane(summary, &source[key])?;
        }
    }
    for (key, field) in [
        ("clutter", "tier"),
        ("perturb", "profile"),
        ("seed", "seed"),
    ] {
        let Some(value) = source.get(key) else {
            continue;
        };
        let field_value = value.get(field).unwrap_or(value);
        let valid = match key {
            "clutter" => matches!(field_value.as_str(), Some("none" | "light" | "dense")),
            "perturb" => matches!(
                field_value.as_str(),
                Some("nominal" | "mild" | "harsh" | "sim2real")
            ),
            "seed" => field_value.as_i64().is_some(),
            _ => unreachable!(),
        };
        if !valid {
            return Err(format!("invalid or unsupported {key} in run metadata"));
        }
        let previous = &summary["metadata"][key];
        if previous.is_null() {
            summary["metadata"][key] = value.clone();
        } else if previous.get(field).unwrap_or(previous) != value.get(field).unwrap_or(value) {
            return Err(format!("inconsistent {key} in run metadata"));
        }
    }
    Ok(())
}

fn perception(record: &Value, path: &Path) -> Result<&'static str, String> {
    match record.get("perception") {
        None => Ok("oracle"),
        Some(mode) if mode == "oracle" => Ok("oracle"),
        Some(mode) if mode == "vision" => Ok("vision"),
        Some(mode) => Err(format!("{}: invalid perception {mode}", path.display())),
    }
}

fn evidence(
    base: &Path,
    scene: &str,
    summary: &mut Value,
) -> Result<(Vec<Value>, BufReader<File>), String> {
    let audit = base.with_extension("audit.jsonl");
    let events = json_lines(&audit)?;
    let [initial, .., lock, tail] = events.as_slice() else {
        return Err(format!("{}: incomplete audit", audit.display()));
    };
    if initial["kind"] != "initial_state" || initial["state"]["scene"] != scene {
        return Err(format!(
            "{}: expected initial_state for {scene}",
            audit.display()
        ));
    }
    lane(summary, initial).map_err(|e| format!("{}: {e}", audit.display()))?;
    lane(summary, &initial["state"]).map_err(|e| format!("{}: {e}", audit.display()))?;
    let observed = perception(initial, &audit)?;
    if summary["perception"] != observed {
        return Err(format!(
            "{}: perception {observed} disagrees with summary.json perception {}",
            audit.display(),
            summary["perception"]
        ));
    }
    if lock["kind"] != "final_lock" || tail["kind"] != "transcript_tail" {
        return Err(format!("{}: missing end of audit", audit.display()));
    }
    let mut previous_ms = 0.;
    for (i, event) in events.iter().enumerate() {
        if event["seq"] != i || !event["kind"].is_string() {
            return Err(format!(
                "{}:{}: invalid seq or kind",
                audit.display(),
                i + 1
            ));
        }
        previous_ms = event["t_ms"]
            .as_f64()
            .filter(|&ms| ms.is_finite() && ms >= previous_ms)
            .ok_or_else(|| format!("{}:{}: invalid or decreasing t_ms", audit.display(), i + 1))?;
    }
    let path = base.with_extension("physics.jsonl");
    let at = |e| format!("{}: {e}", path.display());
    let mut physics = BufReader::new(File::open(&path).map_err(at)?);
    let mut first = String::new();
    physics.read_line(&mut first).map_err(at)?;
    let frame = serde_json::from_str(&first).map_err(|e| format!("{}:1: {e}", path.display()))?;
    lane(summary, &frame).map_err(|e| format!("{}: {e}", path.display()))?;
    compatibility::validate(&events, summary, scene.starts_with("room:"))
        .map_err(|e| format!("{}: {e}", audit.display()))?;
    physics.rewind().map_err(at)?;
    Ok((events, physics))
}

/// Score the trials in `source` in their original order, writing only to a new
/// directory. A completed report may contain failures or preserved infra rows.
pub fn run(source: &Path, out: &Path) -> Result<(), String> {
    if out.try_exists().map_err(|e| e.to_string())? {
        return Err(format!("output already exists: {}", out.display()));
    }
    let source = source
        .canonicalize()
        .map_err(|e| format!("{}: {e}", source.display()))?;
    let summary_path = source.join("summary.json");
    let mut summary: Value =
        serde_json::from_str(&read(&summary_path)?).map_err(|e| format!("summary.json: {e}"))?;
    let tasks = match summary["suite"].as_str() {
        Some(universal::SUITE) => Some(universal::tasks()),
        Some(room_tidy::SUITE) => None,
        _ => {
            return Err(format!(
                "summary.json: unsupported suite {}",
                summary["suite"]
            ));
        }
    };
    if summary.get("rejudged_from").is_some() {
        return Err("expected an original run, not a rejudged directory".into());
    }
    if !summary["metadata"].is_null() && !summary["metadata"].is_object() {
        return Err("summary.json: expected metadata object".into());
    }
    summary["perception"] = json!(perception(&summary, &summary_path)?);
    let original = summary.clone();
    lane(&mut summary, &original).map_err(|e| format!("{}: {e}", summary_path.display()))?;
    let metadata = source.join("metadata.json");
    if metadata.try_exists().map_err(|e| e.to_string())? {
        let meta =
            serde_json::from_str(&read(&metadata)?).map_err(|e| format!("metadata.json: {e}"))?;
        lane(&mut summary, &meta).map_err(|e| format!("{}: {e}", metadata.display()))?;
    }
    let mut rows = json_lines(&source.join("trials.jsonl"))?;
    if rows.is_empty() || summary["planned"] != rows.len() {
        return Err(format!(
            "trials.jsonl: {} rows for planned {}",
            rows.len(),
            summary["planned"]
        ));
    }

    let mut seen = HashSet::new();
    let mut changes = Vec::new();
    let mut rescored = 0;
    let mut total = Score::default();
    let mut families = BTreeMap::<_, Score>::new();
    let mut skipped = Vec::new();
    let (mut passed, mut hard) = (0, 0);
    for (i, row) in rows.iter_mut().enumerate() {
        let invalid = || format!("trials.jsonl:{}: invalid trial", i + 1);
        let id = row["id"].as_str().ok_or_else(invalid)?;
        let rep = row["rep"]
            .as_u64()
            .and_then(|r| u32::try_from(r).ok())
            .ok_or_else(invalid)?;
        if !seen.insert((id.to_owned(), rep)) {
            return Err(format!("trials.jsonl: duplicate trial {id}-{rep}"));
        }
        let before = match (row.get("status"), row.get("infra"), row.get("verdict")) {
            (Some(status), None, None) if status == "skipped_unsupported" && tasks.is_some() => {
                None
            }
            (None, Some(Value::String(_)), None) => None,
            (None, None, Some(v)) => match v["status"].as_str() {
                Some(status @ ("pass" | "fail")) => Some(status),
                Some("missing") if tasks.is_some() => None,
                _ => return Err(invalid()),
            },
            _ => return Err(invalid()),
        };
        let base = source.join(format!("{id}-{rep}"));
        let at = |e| format!("{}: {e}", base.with_extension("physics.jsonl").display());
        let verdict = if let Some(tasks) = &tasks {
            let task = tasks
                .iter()
                .find(|t| t.id == id)
                .ok_or_else(|| format!("unknown universal task {id}"))?;
            let family = families.entry(task.family).or_default();
            if row.get("status").is_some() {
                total.skipped_unsupported += 1;
                family.skipped_unsupported += 1;
                skipped.push(row.clone());
                None
            } else {
                let verdict = if before.is_some() {
                    let (events, mut physics) = evidence(&base, &task.scene(), &mut summary)?;
                    let mut raw = String::new();
                    physics
                        .read_to_string(&mut raw)
                        .map_err(|e| at(e.to_string()))?;
                    let v = universal::rules::judge(task, &events[0]["state"], &events, &raw)
                        .map_err(at)?;
                    if v.status == Status::Missing {
                        return Err(format!("{id}-{rep}: missing evidence for a scored trial"));
                    }
                    Some(v)
                } else {
                    None
                };
                let result = verdict.ok_or_else(|| format!("{id}-{rep}: preserved unscored trial"));
                total.record(&result);
                family.record(&result);
                result.ok().map(|v| json!(v))
            }
        } else {
            let task = room_tidy::select(&[id.to_owned()])?[0];
            if before.is_some() {
                let (events, physics) = evidence(&base, &format!("room:{id}"), &mut summary)?;
                let v = room_tidy::judge(task, &events, physics).map_err(at)?;
                passed += usize::from(v.pass);
                hard += usize::from(v.hard);
                Some(json!(v))
            } else {
                None
            }
        };
        if let (Some(before), Some(v)) = (before, verdict) {
            rescored += 1;
            if v["status"] != before {
                changes.push(json!({"id":id,"rep":rep,"before":before,"after":v["status"]}));
            }
            row["verdict"] = v;
            row["rescored"] = json!(true);
        } else {
            row["rescored"] = json!(false);
        }
    }
    let preserved = rows.len() - rescored;
    let counts = if tasks.is_some() {
        summary["families"] = json!(families);
        summary["skipped_tasks"] = json!(skipped);
        json!(total)
    } else {
        json!({"scored":rescored,"passed":passed,"failed":rescored-passed,
               "hard_violations":hard,"infra":preserved})
    };
    if let (Value::Object(summary), Value::Object(counts)) = (&mut summary, counts) {
        summary.extend(counts);
    }
    summary["planned"] = json!(rows.len());
    summary["rejudged_from"] = json!(source);
    summary["scorer_version"] = json!(env!("CARGO_PKG_VERSION"));
    let report = json!({"rescored":rescored,"preserved":preserved,
                        "changed":changes.len(),"changes":changes});

    fs::create_dir(out).map_err(|e| format!("{}: {e}", out.display()))?;
    let mut trials = File::create_new(out.join("trials.jsonl")).map_err(|e| e.to_string())?;
    for row in rows {
        writeln!(trials, "{row}").map_err(|e| format!("trials.jsonl: {e}"))?;
        let id = row["id"].as_str().expect("validated trial ID");
        write_json(&out.join(format!("{id}-{}.verdict.json", row["rep"])), &row)?;
    }
    write_json(&out.join("report.json"), &report)?;
    let pending = out.join("summary.json.tmp");
    write_json(&pending, &summary)?;
    fs::rename(pending, out.join("summary.json")).map_err(|e| format!("summary.json: {e}"))
}
