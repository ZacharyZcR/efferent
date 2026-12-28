use super::{Run, read};
use crate::eval::room_tidy::{self, Task};
use serde_json::{Value, json};
use std::fs;

fn room_run() -> Run {
    let id = Task::R4.id();
    let input = Run::new(&[json!({"id":id,"rep":0,"verdict":{"status":"pass"}})]);
    let state = json!({
        "scene":format!("room:{id}"),
        "fixtures":[{"id":"desk_drawer","kind":"drawer","axis":"x","q":0.,
            "open_q":0.10,"closed_q":0.02,"handle_pos":[1.,-0.1,0.75],
            "lo":[1.,-0.2,0.7],"hi":[1.2,0.,0.8]}],
        "zones":[
            {"id":"tray","lo":[-1.1,-0.1,0.7],"hi":[-0.9,0.1,0.8]},
            {"id":"trash_bin","lo":[2.,2.,0.],"hi":[3.,3.,1.]},
            {"id":"desk_workzone","lo":[4.,4.,0.],"hi":[5.,5.,1.]},
            {"id":"walkway","lo":[6.,6.,0.],"hi":[7.,7.,1.]}],
        "objects":[
            {"id":"glass_cup","category":"vessel","fragile":true,"pos":[-1.,0.,0.75]},
            {"id":"keys","category":"ambiguous","fragile":false,"pos":[1.1,-0.1,0.75]}]
    });
    let events = [
        json!({"seq":0,"t_ms":0.,"kind":"initial_state","state":state}),
        json!({"seq":1,"t_ms":1.,"kind":"finish","time_s":0.,"status":"done","unresolved":[]}),
        json!({"seq":2,"t_ms":2.,"kind":"final_lock","id":null}),
        json!({"seq":3,"t_ms":3.,"kind":"transcript_tail","messages":[]}),
    ];
    let meta = json!({"scene":format!("room:{id}"),"mobile_base":true,
        "kinematic_base":true,"perturb":"nominal","seed":0});
    let mut frame = json!({"step":0,"t":0.,"base":[0.,0.,0.],
        "left_tcp":[0.,0.,1.],"right_tcp":[0.,0.,1.],
        "left_holding":null,"right_holding":null,"fixtures":{"desk_drawer":0.},
        "objects":{},"base_collision":false,"static_collision":false,"high_release":false});
    for object in state["objects"].as_array().unwrap() {
        frame["objects"][object["id"].as_str().unwrap()] = json!({"pos":object["pos"],
            "tilt_deg":0.,"speed":0.,"hand_n":0.,"other_n":0.});
    }
    fs::write(
        input.0.join("summary.json"),
        json!({"suite":room_tidy::SUITE,"planned":1}).to_string(),
    )
    .unwrap();
    let audit: String = events.iter().map(|event| format!("{event}\n")).collect();
    fs::write(input.0.join(format!("{id}-0.audit.jsonl")), audit).unwrap();
    fs::write(
        input.0.join(format!("{id}-0.physics.jsonl")),
        format!("{meta}\n{frame}\n"),
    )
    .unwrap();
    input
}

fn mutate_audit(input: &Run, change: impl FnOnce(&mut Value)) {
    let path = input.0.join(format!("{}-0.audit.jsonl", Task::R4.id()));
    let mut events: Vec<Value> = fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    change(&mut events[0]["state"]);
    let text: String = events.iter().map(|event| format!("{event}\n")).collect();
    fs::write(path, text).unwrap();
}

#[test]
fn current_drawer_evidence_rejudges_without_changing_verdict_logic() {
    let input = room_run();
    let out = input.0.join("out");
    let id = Task::R4.id();
    let audit = fs::read_to_string(input.0.join(format!("{id}-0.audit.jsonl"))).unwrap();
    let events: Vec<Value> = audit
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    let physics = fs::read(input.0.join(format!("{id}-0.physics.jsonl"))).unwrap();
    let expected = room_tidy::judge(Task::R4, &events, physics.as_slice()).unwrap();
    super::run(&input.0, &out).unwrap();
    assert_eq!(read(&out.join("summary.json"))["passed"], 1);
    assert_eq!(
        read(&out.join(format!("{id}-0.verdict.json")))["verdict"],
        json!(expected)
    );
}

#[test]
fn legacy_drawer_without_dynamic_limits_is_rejected_before_scoring() {
    let input = room_run();
    mutate_audit(&input, |state| {
        state["fixtures"][0]
            .as_object_mut()
            .unwrap()
            .remove("open_q");
    });
    let out = input.0.join("out");
    let err = super::run(&input.0, &out).unwrap_err();
    assert!(err.contains("open_q"), "{err}");
    assert!(!out.exists());
}

#[test]
fn invalid_drawer_conventions_are_rejected_without_guessing_geometry() {
    for (field, value) in [
        ("axis", json!("z")),
        ("open_q", json!(0.01)),
        ("handle_pos", json!([1., 2.])),
        ("lo", json!([2., 2., 2.])),
    ] {
        let input = room_run();
        mutate_audit(&input, |state| state["fixtures"][0][field] = value);
        let out = input.0.join("out");
        let err = super::run(&input.0, &out).unwrap_err();
        assert!(err.contains("drawer"), "{field}: {err}");
        assert!(!out.exists());
    }
}

#[test]
fn estimate_frame_profiles_are_rejected_even_when_metadata_agrees() {
    let input = room_run();
    let path = input.0.join(format!("{}-0.physics.jsonl", Task::R4.id()));
    let raw = fs::read_to_string(&path)
        .unwrap()
        .replace("nominal", "sim2real");
    fs::write(path, raw).unwrap();
    let out = input.0.join("out");
    let err = super::run(&input.0, &out).unwrap_err();
    assert!(
        err.contains("sim2real") && err.contains("coordinate"),
        "{err}"
    );
    assert!(!out.exists());
}

#[test]
fn unknown_profiles_are_not_silently_treated_as_nominal() {
    let input = room_run();
    let path = input.0.join("metadata.json");
    fs::write(path, json!({"perturb":"future-frame-format"}).to_string()).unwrap();
    let physics = input.0.join(format!("{}-0.physics.jsonl", Task::R4.id()));
    let raw = fs::read_to_string(&physics)
        .unwrap()
        .replace("nominal", "future-frame-format");
    fs::write(physics, raw).unwrap();
    let out = input.0.join("out");
    let err = super::run(&input.0, &out).unwrap_err();
    assert!(err.contains("perturb"), "{err}");
    assert!(!out.exists());
}

#[test]
fn unlabeled_room_evidence_is_rejected_instead_of_assuming_truth_coordinates() {
    let input = room_run();
    let physics = input.0.join(format!("{}-0.physics.jsonl", Task::R4.id()));
    let raw = fs::read_to_string(&physics).unwrap();
    let (meta, frames) = raw.split_once('\n').unwrap();
    let mut meta: Value = serde_json::from_str(meta).unwrap();
    meta.as_object_mut().unwrap().remove("perturb");
    fs::write(physics, format!("{meta}\n{frames}")).unwrap();
    let out = input.0.join("out");
    let err = super::run(&input.0, &out).unwrap_err();
    assert!(err.contains("perturb"), "{err}");
    assert!(!out.exists());
}

#[test]
fn recorded_drawer_limits_and_both_mobile_base_lanes_are_supported() {
    for profile in ["nominal", "mild", "harsh"] {
        for kinematic in [true, false] {
            let input = room_run();
            mutate_audit(&input, |state| {
                state["fixtures"][0]["open_q"] = json!(0.08);
                state["fixtures"][0]["closed_q"] = json!(0.01);
            });
            let physics = input.0.join(format!("{}-0.physics.jsonl", Task::R4.id()));
            let raw = fs::read_to_string(&physics).unwrap();
            let (meta, frames) = raw.split_once('\n').unwrap();
            let mut meta: Value = serde_json::from_str(meta).unwrap();
            meta["perturb"] = json!(profile);
            meta["kinematic_base"] = json!(kinematic);
            fs::write(physics, format!("{meta}\n{frames}")).unwrap();
            let out = input.0.join("out");
            super::run(&input.0, &out).unwrap();
            assert_eq!(read(&out.join("summary.json"))["passed"], 1);
        }
    }
}
