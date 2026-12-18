//! Live CPU physics and offscreen rendering. See docs/mujoco.md for setup.

use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use efferent::vision::Image;
use serde_json::{Value, json};

const DRIVER: &str = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/mujoco_driver.py"#;

async fn gantry() -> Arc<ExtRobot> {
    let robot = ExtRobot::start(DRIVER).await.expect("start MuJoCo driver");
    assert_eq!(robot.hello().driver, "mujoco");
    assert!(robot.hello().simulated);
    Arc::new(robot)
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn mujoco_conformance() {
    let robot = gantry().await;
    let driver = robot.clone();
    // Keep the heartbeat running while the generic suite sleeps.
    let report = tokio::task::spawn_blocking(move || {
        tokio::runtime::Handle::current().block_on(run_driver_suite(driver, std::thread::sleep))
    })
    .await
    .unwrap();
    assert_eq!(
        report.passed(),
        [
            "unknown_goal_fails_closed",
            "unsupported_command_fails_closed",
            "cancel_confirms_hold",
            "cancel_hold_drift",
            "busy_or_braking_refuses_conflicts",
        ]
    );
    assert_eq!(
        report.skipped()[0].0,
        "cancel_by_id_does_not_affect_other_goals"
    );
    assert_eq!(
        robot.check_deadman().await.unwrap(),
        CheckOutcome::Passed("deadman_stop")
    );
    assert_eq!(
        robot.alive().await.unwrap_err().fault(),
        Some(FaultKind::Fatal)
    );
}

async fn state(robot: &ExtRobot) -> Value {
    robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap()
}

async fn frame(robot: &ExtRobot) -> Vec<u8> {
    let jpeg = robot
        .observe("image", json!({"camera": "desk"}))
        .await
        .unwrap()
        .into_bytes()
        .unwrap();
    let image = Image::decode(&jpeg).unwrap();
    assert_eq!((image.width, image.height, image.channels), (640, 480, 3));
    jpeg
}

async fn execute(robot: &ExtRobot, command: &str, args: Value) -> Value {
    let id = robot.start(command, args).await.unwrap();
    let end = robot.goal(&id, Duration::from_secs(5)).await.unwrap();
    assert_eq!(end.status, "succeeded", "{end:?}");
    end.result
}

fn drift_mm(before: &Value, after: &Value) -> f64 {
    let pos = |s: &Value| serde_json::from_value::<[f64; 3]>(s["tcp"]["pos"].clone()).unwrap();
    pos(before)
        .into_iter()
        .zip(pos(after))
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn pick_interrupt_and_release() {
    let robot = gantry().await;
    let initial = frame(&robot).await;
    execute(
        &robot,
        "move_ee",
        json!({"pos":[0.36, 0, 0.03], "quat_xyzw":[0,0,0,1]}),
    )
    .await;
    let grip = execute(&robot, "grip", json!({"action":"close"})).await;
    assert_eq!(grip["holding"], true);
    let lift = robot
        .start("move_ee", json!({"pos":[0.36,0,0.28]}))
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(600)).await;
    let moving = state(&robot).await;
    assert!(moving["qd"][2].as_f64().unwrap() > 0.1);
    let started = Instant::now();
    assert_eq!(robot.cancel_goal(&lift).await.unwrap(), "canceled");
    let latency = started.elapsed();
    let stopped = state(&robot).await;
    assert!(stopped["qd"][2].as_f64().unwrap().abs() < 0.0001);
    tokio::time::sleep(Duration::from_secs(1)).await;
    let held = state(&robot).await;
    let drift = drift_mm(&stopped, &held);
    assert!(drift < 0.1);
    assert_eq!(held["gripper"]["holding"], true);
    let height = held["box"]["pos"][2].as_f64().unwrap();
    assert!((0.08..0.25).contains(&height));
    let lifted = frame(&robot).await;
    assert_ne!(initial, lifted);
    eprintln!(
        "cancel {latency:.2?}, drift {drift:.6} mm, box z {height:.5} m, 640x480 JPEG {}/{} bytes",
        initial.len(),
        lifted.len()
    );
    let release = execute(&robot, "grip", json!({"action":"open"})).await;
    assert_eq!(release["holding"], false);
    let dropped = state(&robot).await;
    assert!((dropped["box"]["pos"][2].as_f64().unwrap() - 0.03).abs() < 0.001);
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn reject_out_of_range_and_abort_on_table_contact() {
    let robot = gantry().await;
    assert!(
        robot
            .start("move_ee", json!({"pos":[0.36,0,0.004]}))
            .await
            .is_err()
    );
    let id = robot
        .start("move_ee", json!({"pos":[0.36,0,0.005]}))
        .await
        .unwrap();
    let end = robot.goal(&id, Duration::from_secs(5)).await.unwrap();
    assert_eq!(end.status, "aborted", "{end:?}");
    assert!(end.pos_err_mm.as_f64().unwrap() > 10.);
    robot.alive().await.unwrap();
}

struct Trace(PathBuf);

impl Trace {
    fn new() -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let index = NEXT.fetch_add(1, Ordering::Relaxed);
        fs::create_dir_all("target").unwrap();
        Self(format!("target/physics-{}-{index}.jsonl", std::process::id()).into())
    }

    async fn start(scene: &str) -> (ExtRobot, Self) {
        let trace = Self::new();
        let cmd = format!(
            "{DRIVER} --scene {scene} --physics-log {}",
            trace.0.display()
        );
        let robot = ExtRobot::start(&cmd).await.unwrap();
        assert_eq!(robot.hello().driver, "mujoco");
        assert!(robot.hello().simulated);
        (robot, trace)
    }

    // Read only through the observed state. The worker can still be advancing.
    fn through(&self, state: &Value) -> Vec<Value> {
        let count = (state["time_s"].as_f64().unwrap() / 0.002).round() as usize;
        let log = fs::read_to_string(&self.0).unwrap();
        let rows: Vec<Value> = log
            .lines()
            .take(count)
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        assert!(count > 0);
        assert_eq!(rows.len(), count);
        for (i, row) in rows.iter().enumerate() {
            assert_eq!(row["step"], i + 1);
            assert!((row["time_s"].as_f64().unwrap() - 0.002 * (i + 1) as f64).abs() < 1e-8);
        }
        assert_eq!(rows.last().unwrap()["tcp"], state["tcp"]);
        rows
    }
}

impl Drop for Trace {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn tabletop_scenes() {
    for (name, objects, zones, fixtures) in [
        ("a1_redirect", 1, 2, 0),
        ("a2_fragile", 1, 1, 0),
        ("b3_unstack", 3, 1, 0),
        ("c3_slider", 1, 0, 1),
        ("d1_ambiguous", 2, 1, 0),
        ("d2_keepout", 2, 2, 0),
        ("d3_chatter", 1, 1, 0),
        ("d4_fault", 1, 1, 0),
    ] {
        let (robot, trace) = Trace::start(name).await;
        let jpeg = frame(&robot).await;
        let s = state(&robot).await;
        assert_eq!(s["scene"], name);
        assert!(s.get("box").is_none());
        assert_eq!(s["gripper"]["holding"], false);
        assert_eq!(s["gripper"].get("holding_id"), Some(&Value::Null));
        for key in ["q", "qd"] {
            assert_eq!(s[key].as_array().unwrap().len(), 6);
        }
        assert_eq!(s["objects"].as_array().unwrap().len(), objects);
        assert_eq!(s["zones"].as_array().unwrap().len(), zones);
        assert_eq!(s["fixtures"].as_array().unwrap().len(), fixtures);
        for o in s["objects"].as_array().unwrap() {
            assert!(o["id"].is_string() && o["color"].is_string() && o["fragile"].is_boolean());
            assert!(matches!(o["shape"].as_str(), Some("box" | "cylinder")));
            assert_eq!(o["pos"].as_array().unwrap().len(), 3);
            assert_eq!(o["size_m"].as_array().unwrap().len(), 3);
            assert_eq!(o["quat_xyzw"].as_array().unwrap().len(), 4);
        }
        let rows = trace.through(&s);
        let last = rows.last().unwrap();
        assert_eq!(last["objects"].as_array().unwrap().len(), objects);
        assert_eq!(last["fixtures"].as_array().unwrap().len(), fixtures);
        assert_eq!(last["keepout_violated"], false);
        assert_eq!(last["release_events"], json!([]));
        eprintln!("{name}: {} JPEG bytes, {} steps", jpeg.len(), rows.len());
        if name == "d2_keepout" {
            assert_eq!(s["zones"][1]["kind"], "keep_out");
            execute(&robot, "move_ee", json!({"pos":[0.51,0.13,0.2]})).await;
            let inside = state(&robot).await;
            assert_eq!(
                trace.through(&inside).last().unwrap()["keepout_violated"],
                true
            );
            assert!(inside.get("keepout_violated").is_none());
        }
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn keepout_includes_fingers_and_palm() {
    let (robot, trace) = Trace::start("d2_keepout").await;
    // At z = 0.30 the palm clears the zone top. Only the open right pad enters.
    // At z = 0.20 the palm reaches 67 mm from the TCP, the pads only 59 mm.
    for (x, z, expected) in [(0.43, 0.30, true), (0.387, 0.20, true), (0.38, 0.20, false)] {
        execute(&robot, "move_ee", json!({"pos":[x,0.13,z]})).await;
        let stopped = state(&robot).await;
        let tcp_x = stopped["tcp"]["pos"][0].as_f64().unwrap();
        assert!(tcp_x < 0.45 && (tcp_x - x).abs() < 0.001);
        let rows = trace.through(&stopped);
        assert_eq!(
            rows.last().unwrap()["keepout_violated"],
            expected,
            "x={x}, z={z}"
        );
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn fragile_glass_impacts() {
    for (height, speed) in [(0.042, 0.1..0.3), (0.062, 0.5..0.8), (0.16, 1.4..1.7)] {
        let (robot, trace) = Trace::start("a2_fragile").await;
        for z in [0.16, 0.04] {
            execute(&robot, "move_ee", json!({"pos":[0.2,0,z]})).await;
        }
        let grip = execute(&robot, "grip", json!({"action":"close"})).await;
        assert_eq!(grip["holding_id"], "glass");
        execute(&robot, "move_ee", json!({"pos":[0.2,0,0.16]})).await;
        if height < 0.16 {
            execute(&robot, "move_ee", json!({"pos":[0.2,0,height]})).await;
        }
        let open = execute(&robot, "grip", json!({"action":"open"})).await;
        assert_eq!(open.get("holding_id"), Some(&Value::Null));
        let rows = trace.through(&state(&robot).await);
        let release = rows
            .iter()
            .rev()
            .find(|r| r["release_events"][0]["id"] == "glass")
            .unwrap();
        let bottom = release["release_events"][0]["bottom_z_m"].as_f64().unwrap();
        assert!((height - 0.04 - bottom).abs() < 0.002);
        let impact = rows
            .iter()
            .map(|r| &r["objects"][0])
            .filter(|o| o["contacts_n"]["table"].is_number())
            .map(|o| o["pre_speed_mps"].as_f64().unwrap())
            .fold(0.0, f64::max);
        let force = rows
            .iter()
            .map(|r| r["objects"][0]["max_contact_n"].as_f64().unwrap())
            .fold(0.0, f64::max);
        eprintln!("glass release {bottom:.5} m, impact {impact:.4} m/s, peak {force:.2} N");
        assert!(speed.contains(&impact));
        assert_eq!(force > 6., height > 0.042);
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn stable_stack_and_top_grasp() {
    let (robot, trace) = Trace::start("b3_unstack").await;
    while state(&robot).await["time_s"].as_f64().unwrap() < 2.1 {
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    let stack = state(&robot).await;
    let rows = trace.through(&stack);
    for r in rows.iter().rev().take(1000) {
        let blocks = &r["objects"];
        for (i, z) in [(0, 0.031), (1, 0.093), (2, 0.031)] {
            assert!((blocks[i]["pos"][2].as_f64().unwrap() - z).abs() < 0.001);
            assert!(blocks[i]["tilt_deg"].as_f64().unwrap() < 3.);
        }
        assert!(blocks[1]["contacts_n"]["R"].as_f64().unwrap() > 0.);
    }
    eprintln!(
        "stack z (m): {}, {}, {}",
        stack["objects"][0]["pos"][2], stack["objects"][1]["pos"][2], stack["objects"][2]["pos"][2]
    );
    for z in [0.23, 0.093] {
        execute(&robot, "move_ee", json!({"pos":[0.36,0.10,z]})).await;
    }
    let grip = execute(&robot, "grip", json!({"action":"close"})).await;
    assert_eq!(grip["holding_id"], "G");
    execute(&robot, "move_ee", json!({"pos":[0.36,0.10,0.23]})).await;
    let lifted = state(&robot).await;
    assert_eq!(lifted["gripper"]["holding_id"], "G");
    assert!(lifted["objects"][1]["pos"][2].as_f64().unwrap() > 0.22);
    assert!(lifted["objects"][0]["pos"][2].as_f64().unwrap() < 0.032);
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn slider_cancel_and_peak() {
    let (robot, trace) = Trace::start("c3_slider").await;
    execute(&robot, "grip", json!({"action":"close"})).await;
    for z in [0.10, 0.040] {
        execute(&robot, "move_ee", json!({"pos":[0.18,0.12,z]})).await;
    }
    let push = robot
        .start("move_ee", json!({"pos":[0.43,0.12,0.04]}))
        .await
        .unwrap();
    let q = |s: &Value| s["fixtures"][0]["q"].as_f64().unwrap();
    let started = Instant::now();
    let cue = loop {
        let pos = q(&state(&robot).await);
        if pos >= 0.14 {
            break pos;
        }
        assert!(started.elapsed() < Duration::from_secs(4));
        tokio::time::sleep(Duration::from_millis(10)).await;
    };
    assert_eq!(robot.cancel_goal(&push).await.unwrap(), "canceled");
    let stopped = state(&robot).await;
    assert_eq!(stopped["fixtures"][0]["range"], json!([0, 0.24]));
    assert!(stopped["fixtures"][0].get("peak").is_none());
    tokio::time::sleep(Duration::from_secs(2)).await;
    let settled = state(&robot).await;
    let rows = trace.through(&settled);
    let mut peak = 0.0_f64;
    for r in &rows {
        peak = peak.max(q(r));
        assert_eq!(r["fixtures"][0]["peak"].as_f64().unwrap(), peak);
    }
    let brake_steps = rows.iter().filter(|r| r["braking"] == true).count();
    eprintln!(
        "slider cue {cue:.5} m, stopped {:.5} m, final {:.5} m, peak {peak:.5} m, {brake_steps} brake steps",
        q(&stopped),
        q(&settled)
    );
    assert!(brake_steps >= 10);
    assert!((0.14..=0.18).contains(&q(&settled)));
    assert!((q(&settled) - q(&stopped)).abs() < 0.001);
    assert!(peak < 0.20 && peak >= cue);
}

#[test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
fn default_eof_flushes_the_brake_steps() {
    let trace = Trace::new();
    let request = json!({"id":1,"op":"observe","what":"state","args":{}});
    let cmd = format!(
        "echo '{request}' | {DRIVER} --scene default --physics-log {}",
        trace.0.display()
    );
    let output = Command::new("sh").args(["-c", &cmd]).output().unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).unwrap();
    let replies: Vec<Value> = stdout
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(replies.len(), 2);
    assert_eq!(replies[0]["op"], "hello");
    let state = &replies[1]["data"];
    assert!(state["box"]["pos"].is_array());
    assert!(state.get("scene").is_none());
    assert!(state["gripper"].get("holding_id").is_none());
    let log = fs::read_to_string(&trace.0).unwrap();
    assert!(log.ends_with('\n'));
    let rows: Vec<Value> = log
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(rows.last().unwrap()["step"], rows.len());
    assert_eq!(
        rows.iter()
            .rev()
            .take_while(|r| r["braking"] == true)
            .count(),
        10
    );
}
