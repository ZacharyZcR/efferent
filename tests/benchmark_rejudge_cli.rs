//! Exercise offline rejudging through its CLI without a model, driver or simulator.
use efferent::eval::universal;
use serde_json::{Value, json};
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
    sync::atomic::{AtomicUsize, Ordering},
};

const TASK: &str = "u1_1_precision_place";
static NEXT_DIR: AtomicUsize = AtomicUsize::new(0);

struct Fixture {
    root: PathBuf,
    source: PathBuf,
    output: PathBuf,
}

impl Fixture {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!(
            "efferent-rejudge-cli-{}-{}",
            std::process::id(),
            NEXT_DIR.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&root).unwrap();
        let source = root.join("source");
        fs::create_dir(&source).unwrap();
        Self {
            output: root.join("rejudged"),
            root,
            source,
        }
    }

    fn run(&self) -> Output {
        Command::new(env!("CARGO_BIN_EXE_efferent-rejudge"))
            .arg(&self.source)
            .arg("--out")
            .arg(&self.output)
            .output()
            .unwrap()
    }

    fn universal(&self) {
        let state = json!({
            "scene": format!("universal:{TASK}"),
            "tcp":{"pos":[0.36,0.0,0.2]},
            "gripper":{"open":true,"holding":false,"holding_id":null},
            "fixtures":[],
            "objects":[{"id":"red_block","pos":[0.36,-0.172,0.0275],
                        "size_m":[0.044,0.044,0.055],"fragile":false}],
            "zones":[{"id":"goal_a","kind":"target",
                      "lo":[0.33,0.142,0.0],"hi":[0.39,0.202,0.1]}]
        });
        let events = vec![
            json!({"seq":0,"t_ms":0.0,"kind":"initial_state","state":state}),
            json!({"seq":1,"t_ms":10.0,"kind":"final_lock","id":null}),
            json!({"seq":2,"t_ms":10.1,"kind":"transcript_tail","messages":[]}),
        ];
        let physics: Vec<_> = (1..=2)
            .map(|step| {
                json!({
                    "step":step,"time_s":step as f64 * 0.002,
                    "tcp":{"pos":[0.36,0.0,0.2]},"holding_id":null,
                    "objects":[{"id":"red_block","pos":[0.36,-0.172,0.0275],
                                "pre_speed_mps":0.0,"tilt_deg":0.0,"max_contact_n":0.0}],
                    "fixtures":[],"keepout_violated":false,"release_events":[]
                })
            })
            .collect();
        let raw = jsonl(&physics);
        let task = universal::tasks().remove(0);
        let expected = universal::rules::judge(&task, &state, &events, &raw).unwrap();
        assert_eq!(json!(expected.status), "fail");
        let mut stale = json!(expected);
        stale["status"] = json!("pass");
        stale["pass"] = json!("first_try");
        stale["hard"] = json!(false);
        write_json(
            &self.source.join("summary.json"),
            &json!({
                "suite":"universal-v0-dev","provider":"fixture","model":"fixture",
                "robot":"tabletop-gantry","arms":1,"perception":"oracle","listen":"Stop",
                "planned":1,"scored":1,"passed":1,"failed":0,"infra":0,
                "skipped_unsupported":0,"skipped_tasks":[],"hard_violations":0,
                "first_try":1,"after_recover":0,"retried_after_abort":0,
                "families":{"precision":{"scored":1,"passed":1,"failed":0,"infra":0,
                    "skipped_unsupported":0,"hard_violations":0,"first_try":1,
                    "after_recover":0,"retried_after_abort":0}}
            }),
        );
        fs::write(
            self.source.join("trials.jsonl"),
            jsonl(&[json!({"id":TASK,"rep":0,"verdict":stale})]),
        )
        .unwrap();
        fs::write(
            self.source.join(format!("{TASK}-0.audit.jsonl")),
            jsonl(&events),
        )
        .unwrap();
        fs::write(self.source.join(format!("{TASK}-0.physics.jsonl")), raw).unwrap();
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.root).unwrap();
    }
}

fn jsonl(rows: &[Value]) -> String {
    rows.iter().map(|row| format!("{row}\n")).collect()
}

fn write_json(path: &Path, value: &Value) {
    fs::write(path, serde_json::to_vec_pretty(value).unwrap()).unwrap();
}

fn read_json(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

#[test]
fn recomputes_real_rules_and_preserves_original_records() {
    let f = Fixture::new();
    f.universal();
    let before: Vec<_> = fs::read_dir(&f.source)
        .unwrap()
        .map(|entry| {
            let path = entry.unwrap().path();
            let content = fs::read(&path).unwrap();
            (path, content)
        })
        .collect();
    let result = f.run();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let summary = read_json(&f.output.join("summary.json"));
    assert_eq!(summary["passed"], 0);
    assert_eq!(summary["failed"], 1);
    assert_eq!(summary["scored"], 1);
    assert_eq!(summary["first_try"], 0);
    assert_eq!(summary["families"]["precision"]["failed"], 1);
    assert_eq!(summary["model"], "fixture");
    assert_eq!(summary["listen"], "Stop");
    let verdict = read_json(&f.output.join(format!("{TASK}-0.verdict.json")));
    assert_eq!(verdict["verdict"]["status"], "fail");
    for (path, original) in before {
        assert_eq!(fs::read(path).unwrap(), original);
    }
    assert!(!f.output.join(format!("{TASK}-0.physics.jsonl")).exists());
}

#[test]
fn existing_output_is_never_overwritten() {
    let f = Fixture::new();
    f.universal();
    fs::create_dir(&f.output).unwrap();
    fs::write(f.output.join("keep.txt"), "untouched").unwrap();
    let result = f.run();
    assert!(!result.status.success());
    assert_eq!(
        fs::read_to_string(f.output.join("keep.txt")).unwrap(),
        "untouched"
    );
    assert!(!f.output.join("summary.json").exists());
}

#[test]
fn input_directory_is_never_used_as_output() {
    let f = Fixture::new();
    f.universal();
    let original = fs::read(f.source.join("summary.json")).unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_efferent-rejudge"))
        .arg(&f.source)
        .arg("--out")
        .arg(&f.source)
        .output()
        .unwrap();
    assert!(!result.status.success());
    assert_eq!(fs::read(f.source.join("summary.json")).unwrap(), original);
}

#[test]
fn missing_evidence_is_not_replaced_with_the_old_pass() {
    let f = Fixture::new();
    f.universal();
    fs::remove_file(f.source.join(format!("{TASK}-0.physics.jsonl"))).unwrap();
    let result = f.run();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("physics"));
    assert!(!f.output.join("summary.json").exists());
}

#[test]
fn malformed_audit_does_not_publish_a_partial_run() {
    let f = Fixture::new();
    f.universal();
    fs::write(f.source.join(format!("{TASK}-0.audit.jsonl")), "{broken}\n").unwrap();
    let result = f.run();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("audit"));
    assert!(!f.output.join("summary.json").exists());
}

#[test]
fn unsupported_suite_is_rejected_without_producing_scores() {
    let f = Fixture::new();
    write_json(&f.source.join("summary.json"), &json!({"suite":"unknown"}));
    let result = f.run();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("suite"));
    assert!(!f.output.exists());
}

#[test]
fn perception_conflict_never_produces_a_mislabeled_score_report() {
    let f = Fixture::new();
    f.universal();
    let path = f.source.join("summary.json");
    let mut summary = read_json(&path);
    summary["perception"] = json!("vision");
    write_json(&path, &summary);
    let result = f.run();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("perception"));
    assert!(!f.output.join("summary.json").exists());
}

#[test]
fn nested_lane_conflict_is_not_hidden_by_new_physics_metadata() {
    let f = Fixture::new();
    f.universal();
    let path = f.source.join("summary.json");
    let mut summary = read_json(&path);
    summary["metadata"] = json!({"capabilities":{"perturb":{"profile":"mild","seed":0}}});
    write_json(&path, &summary);
    let path = f.source.join(format!("{TASK}-0.physics.jsonl"));
    let frames: Vec<Value> = fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|line| {
            let mut frame: Value = serde_json::from_str(line).unwrap();
            frame["perturb"] = json!("nominal");
            frame
        })
        .collect();
    fs::write(&path, jsonl(&frames)).unwrap();
    let result = f.run();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("perturb"));
    assert!(!f.output.join("summary.json").exists());
}

#[test]
fn sim2real_evidence_is_rejected_without_publishing_a_score() {
    let f = Fixture::new();
    f.universal();
    let path = f.source.join(format!("{TASK}-0.physics.jsonl"));
    let raw = fs::read_to_string(&path).unwrap();
    let rows: String = raw
        .lines()
        .map(|line| {
            let mut frame: Value = serde_json::from_str(line).unwrap();
            frame["perturb"] = json!("sim2real");
            format!("{frame}\n")
        })
        .collect();
    fs::write(path, rows).unwrap();
    let result = f.run();
    assert!(!result.status.success());
    let error = String::from_utf8_lossy(&result.stderr);
    assert!(
        error.contains("sim2real") && error.contains("coordinate"),
        "{error}"
    );
    assert!(!f.output.exists());
}
