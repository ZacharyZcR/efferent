use super::run;
use crate::eval::{tabletop::Audit, universal};
use serde_json::{Value, json};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::atomic::{AtomicUsize, Ordering},
};

const ID: &str = "u1_1_precision_place";

struct Run(PathBuf);

impl Run {
    fn new(rows: &[Value]) -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let root = std::env::temp_dir().join(format!(
            "efferent-rejudge-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&root).unwrap();
        let summary = json!({
            "suite":universal::SUITE, "planned":rows.len(), "passed":99, "infra":99,
            "families":{"stale":{}}, "perception":"oracle", "provider":"scripted",
            "model":"fixture", "robot":"arm", "listen":"Steer"
        });
        fs::write(root.join("summary.json"), summary.to_string()).unwrap();
        let lines: String = rows.iter().map(|row| format!("{row}\n")).collect();
        fs::write(root.join("trials.jsonl"), lines).unwrap();
        Self(root)
    }

    fn evidence(&self, rep: u32, x: f64) {
        let base = self.0.join(format!("{ID}-{rep}"));
        let audit = Audit::default();
        audit.record(
            "initial_state",
            json!({"state":{
                "scene":format!("universal:{ID}"),
                "objects":[{"id":"red_block","size_m":[0.05,0.05,0.06]}],
                "zones":[{"id":"goal_a","lo":[1.7,-0.1,0.],"hi":[1.9,0.1,0.2]}]
            }}),
        );
        audit.record("final_lock", json!({"id":null}));
        audit.record("transcript_tail", json!({"messages":[]}));
        fs::write(base.with_extension("audit.jsonl"), audit.jsonl()).unwrap();
        let frame = json!({
            "step":0,"time_s":0.,"tcp":[1.,0.,0.2],"holding_id":null,
            "objects":[{"id":"red_block","pos":[x,0.,0.03],"pre_speed_mps":0.,
                        "tilt_deg":0.,"max_contact_n":0.,"hand_contacts_n":{}}],
            "fixtures":[],"keepout_violated":false,"release_events":[]
        });
        fs::write(base.with_extension("physics.jsonl"), format!("{frame}\n")).unwrap();
    }
}

impl Drop for Run {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

fn read(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

#[test]
fn compiled_task_and_physics_replace_old_verdict_and_rebuild_counts() {
    let old = json!({"status":"pass","hard":true,"task":{"id":"wrong"},"pass":"after_recover"});
    let input = Run::new(&[
        json!({"id":ID,"rep":0,"verdict":old}),
        json!({"id":ID,"rep":1,"verdict":old}),
    ]);
    input.evidence(0, 1.8);
    input.evidence(1, 1.3);
    let root = &input.0;
    let out = root.join("out");
    let original = fs::read(root.join("trials.jsonl")).unwrap();
    let source = root.join(format!("{ID}-1.verdict.json"));
    fs::write(&source, old.to_string()).unwrap();
    run(root, &out).unwrap();
    assert_eq!(fs::read(root.join("trials.jsonl")).unwrap(), original);
    assert_eq!(read(&source), old);
    let summary = read(&out.join("summary.json"));
    assert_eq!(summary["scored"], 2);
    assert_eq!(summary["passed"], 1);
    assert_eq!(summary["failed"], 1);
    assert_eq!(summary["hard_violations"], 0);
    assert_eq!(summary["infra"], 0);
    assert_eq!(summary["families"]["precision"]["first_try"], 1);
    assert!(summary["families"].get("stale").is_none());
    assert_eq!(summary["model"], "fixture");
    assert_eq!(summary["scorer_version"], env!("CARGO_PKG_VERSION"));
    assert_eq!(
        summary["rejudged_from"],
        json!(root.canonicalize().unwrap())
    );
    let row = read(&out.join(format!("{ID}-1.verdict.json")));
    assert_eq!(row["rescored"], true);
    assert_eq!(row["verdict"]["status"], "fail");
    assert_eq!(row["verdict"]["task"]["id"], ID);
    assert!(!out.join(format!("{ID}-1.physics.jsonl")).exists());
    let report = read(&out.join("report.json"));
    assert_eq!(report["rescored"], 2);
    assert_eq!(report["changed"], 1);
    assert_eq!(
        report["changes"],
        json!([{"id":ID,"rep":1,"before":"pass","after":"fail"}])
    );
}

#[test]
fn unscored_trials_keep_reasons_and_count_as_preserved() {
    let rows = [
        json!({"id":ID,"rep":0,"status":"skipped_unsupported","reason":"no arm"}),
        json!({"id":ID,"rep":1,"infra":"driver closed"}),
        json!({"id":ID,"rep":2,"verdict":{"status":"missing"}}),
    ];
    let input = Run::new(&rows);
    let out = input.0.join("out");
    run(&input.0, &out).unwrap();
    for (rep, original) in rows.iter().enumerate() {
        let mut row = read(&out.join(format!("{ID}-{rep}.verdict.json")));
        assert_eq!(
            row.as_object_mut().unwrap().remove("rescored"),
            Some(json!(false))
        );
        assert_eq!(&row, original);
    }
    let summary = read(&out.join("summary.json"));
    assert_eq!(summary["skipped_unsupported"], 1);
    assert_eq!(summary["skipped_tasks"][0]["reason"], "no arm");
    assert_eq!(summary["families"]["precision"]["infra"], 2);
    assert_eq!(summary["scored"], 0);
    let report = read(&out.join("report.json"));
    assert_eq!(report["preserved"], 3);
    assert_eq!(report["rescored"], 0);
}

#[test]
fn existing_output_and_input_are_never_overwritten() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"infra":"error"})]);
    let out = input.0.join("existing");
    fs::create_dir(&out).unwrap();
    for dir in [&input.0, &out] {
        assert!(run(&input.0, dir).is_err());
    }
    assert_eq!(read(&input.0.join("summary.json"))["passed"], 99);
    assert_eq!(fs::read_dir(out).unwrap().count(), 0);
}

#[test]
fn invalid_or_duplicate_trials_never_publish_a_summary() {
    let row = json!({"id":ID,"rep":0,"infra":"error"});
    for rows in [
        vec![],
        vec![row.clone(), row],
        vec![json!({"id":"unknown","rep":0,"infra":"error"})],
        vec![json!({"id":ID,"rep":-1,"infra":"error"})],
        vec![json!({"id":ID,"rep":0,"infra":"error","verdict":{"status":"pass"}})],
    ] {
        let input = Run::new(&rows);
        let out = input.0.join("out");
        assert!(run(&input.0, &out).is_err());
        assert!(!out.join("summary.json").exists());
    }
}

#[test]
fn scored_trials_require_complete_evidence() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"verdict":{"status":"pass"}})]);
    for (i, (suffix, contents)) in [
        ("audit.jsonl", None),
        ("audit.jsonl", Some("{}\n")),
        ("physics.jsonl", None),
        ("physics.jsonl", Some("{broken")),
    ]
    .into_iter()
    .enumerate()
    {
        input.evidence(0, 1.8);
        let path = input.0.join(format!("{ID}-0.{suffix}"));
        match contents {
            Some(text) => fs::write(path, text).unwrap(),
            None => fs::remove_file(path).unwrap(),
        }
        let out = input.0.join(format!("out-{i}"));
        let err = run(&input.0, &out).unwrap_err();
        assert!(err.contains(suffix) && err.contains(ID), "{err}");
        assert!(!out.join("summary.json").exists());
    }
}

#[test]
fn vision_must_match_the_audit_and_the_summary() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"verdict":{"status":"pass"}})]);
    input.evidence(0, 1.8);
    let audit = input.0.join(format!("{ID}-0.audit.jsonl"));
    let contents = fs::read_to_string(&audit).unwrap();
    let (first, rest) = contents.split_once('\n').unwrap();
    let mut initial: Value = serde_json::from_str(first).unwrap();
    initial["perception"] = json!("vision");
    fs::write(&audit, format!("{initial}\n{rest}")).unwrap();
    let out = input.0.join("out");
    let err = run(&input.0, &out).unwrap_err();
    assert!(
        err.contains("audit.jsonl") && err.contains("perception"),
        "{err}"
    );
    assert!(!out.join("summary.json").exists());

    let path = input.0.join("summary.json");
    let mut summary = read(&path);
    summary["perception"] = json!("vision");
    fs::write(&path, summary.to_string()).unwrap();
    run(&input.0, &out).unwrap();
    assert_eq!(read(&out.join("summary.json"))["perception"], "vision");
    assert_eq!(
        read(&out.join("trials.jsonl"))["verdict"]["perception"],
        "vision"
    );

    fs::write(&audit, contents).unwrap();
    let err = run(&input.0, &input.0.join("mismatch")).unwrap_err();
    assert!(
        err.contains("audit.jsonl") && err.contains("perception"),
        "{err}"
    );
}

#[test]
fn legacy_perception_defaults_to_oracle_but_unknown_modes_are_errors() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"verdict":{"status":"pass"}})]);
    input.evidence(0, 1.8);
    let path = input.0.join("summary.json");
    let mut summary = read(&path);
    summary.as_object_mut().unwrap().remove("perception");
    fs::write(&path, summary.to_string()).unwrap();
    let out = input.0.join("out");
    run(&input.0, &out).unwrap();
    assert_eq!(read(&out.join("summary.json"))["perception"], "oracle");
    summary["perception"] = json!("unknown");
    fs::write(&path, summary.to_string()).unwrap();
    let err = run(&input.0, &input.0.join("invalid")).unwrap_err();
    assert!(
        err.contains("summary.json") && err.contains("perception"),
        "{err}"
    );
}

#[test]
fn lane_metadata_survives_without_physics_and_conflicts_fail() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"verdict":{"status":"pass"}})]);
    input.evidence(0, 1.8);
    let clutter = json!({"tier":"dense","seed":-9});
    let meta = json!({"hello":{"capabilities":{"clutter":clutter}}});
    fs::write(input.0.join("metadata.json"), meta.to_string()).unwrap();
    let path = input.0.join(format!("{ID}-0.physics.jsonl"));
    let mut frame = read(&path);
    frame["clutter"] = json!("dense");
    frame["perturb"] = json!("mild");
    frame["seed"] = json!(-9);
    fs::write(&path, format!("{frame}\n")).unwrap();
    let out = input.0.join("out");
    run(&input.0, &out).unwrap();
    let summary = read(&out.join("summary.json"));
    assert_eq!(summary["metadata"]["clutter"], clutter);
    assert_eq!(summary["metadata"]["perturb"], "mild");
    assert_eq!(summary["metadata"]["seed"], -9);
    frame["clutter"] = json!("light");
    fs::write(&path, format!("{frame}\n")).unwrap();
    let conflict = input.0.join("conflict");
    let err = run(&input.0, &conflict).unwrap_err();
    assert!(
        err.contains("physics.jsonl") && err.contains("clutter"),
        "{err}"
    );
    assert!(!conflict.join("summary.json").exists());
}

#[test]
fn room_infra_is_preserved_without_opening_evidence() {
    let id = crate::eval::room_tidy::Task::R4.id();
    let input = Run::new(&[json!({"id":id,"rep":0,"infra":"driver closed"})]);
    let summary = json!({"suite":crate::eval::room_tidy::SUITE,"planned":1,"passed":1,"scored":1});
    fs::write(input.0.join("summary.json"), summary.to_string()).unwrap();
    let out = input.0.join("out");
    run(&input.0, &out).unwrap();
    let summary = read(&out.join("summary.json"));
    assert_eq!(summary["infra"], 1);
    for key in ["scored", "passed", "failed", "hard_violations"] {
        assert_eq!(summary[key], 0);
    }
    let row = read(&out.join("trials.jsonl"));
    assert_eq!(row["infra"], "driver closed");
    assert_eq!(row["rescored"], false);
    assert_eq!(read(&out.join("report.json"))["preserved"], 1);
}

#[test]
fn audit_rejects_unterminated_records_and_time_going_backwards() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"verdict":{"status":"pass"}})]);
    input.evidence(0, 1.8);
    let path = input.0.join(format!("{ID}-0.audit.jsonl"));
    let audit = fs::read_to_string(&path).unwrap();
    fs::write(&path, audit.trim_end()).unwrap();
    let err = run(&input.0, &input.0.join("truncated")).unwrap_err();
    assert!(err.contains("audit.jsonl"), "{err}");
    let (first, rest) = audit.split_once('\n').unwrap();
    let mut initial: Value = serde_json::from_str(first).unwrap();
    initial["t_ms"] = json!(1e20);
    fs::write(&path, format!("{initial}\n{rest}")).unwrap();
    let err = run(&input.0, &input.0.join("backwards")).unwrap_err();
    assert!(err.contains("audit.jsonl") && err.contains("t_ms"), "{err}");
}

#[test]
fn conflicting_lanes_in_the_source_summary_are_rejected() {
    let input = Run::new(&[json!({"id":ID,"rep":0,"infra":"driver closed"})]);
    let path = input.0.join("summary.json");
    let mut summary = read(&path);
    summary["perturb"] = json!("mild");
    summary["metadata"] = json!({"capabilities":{"perturb":{"profile":"harsh","seed":5}}});
    fs::write(&path, summary.to_string()).unwrap();
    let out = input.0.join("out");
    let err = run(&input.0, &out).unwrap_err();
    assert!(
        err.contains("summary.json") && err.contains("perturb"),
        "{err}"
    );
    assert!(!out.join("summary.json").exists());
}

mod compatibility;
