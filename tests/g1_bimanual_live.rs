//! `--pack g1-bimanual` end to end.
//!
//! The CLI tests run by default: `run` and `serve` refuse an external driver that does not declare
//! `capabilities.simulated=true` (the reference `fake_arm.py`). The live tests drive the real CPU MuJoCo
//! Unitree G1 driver (simulation only, no G1 hardware) through the pack's plans and the runner; see
//! docs/g1-bimanual.md and docs/g1-sim.md for MuJoCo and asset setup.

use std::process::Stdio;
use std::sync::Arc;
use std::time::Duration;

use efferent::driver::Driver;
use efferent::ext::ExtRobot;
use efferent::pack::Pack;
use efferent::pack::g1_bimanual::G1Bimanual;
use efferent::pack::g1_bimanual::tools::{self, Call};
use efferent::robot::Arm;
use efferent::runner::{Event, Outcome, Runner};
use serde_json::{Value, json};
use tokio::process::Command;
use tokio::sync::mpsc;

const DRIVER_BIN: &str = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/g1_mujoco_driver.py"#;

#[tokio::test]
async fn run_and_serve_refuse_a_driver_that_is_not_simulated() {
    for command in ["run", "serve"] {
        let out = Command::new(env!("CARGO_BIN_EXE_efferent"))
            .args([command, "--pack", "g1-bimanual", "--robot", "ext"])
            .args(["--driver-cmd", "python3 tools/drivers/fake_arm.py"])
            .args([
                "--provider",
                "openai",
                "--base-url",
                "http://127.0.0.1:9",
                "--model",
                "m",
                "--key",
                "none",
            ])
            .args(if command == "run" {
                &["--no-approval"][..]
            } else {
                &[]
            })
            .stdin(Stdio::null())
            .kill_on_drop(true)
            .output()
            .await
            .unwrap();
        let err = String::from_utf8_lossy(&out.stderr);
        assert!(!out.status.success(), "{command}: {err}");
        assert!(
            err.contains("--pack g1-bimanual is validated only in simulation"),
            "{command}: {err}"
        );
    }
}

struct Bench {
    robot: Arc<ExtRobot>,
    runner: Runner<ExtRobot>,
    events: mpsc::UnboundedReceiver<Event>,
}

impl Bench {
    async fn start(scene: &str) -> Bench {
        let robot = ExtRobot::start(&format!("{DRIVER_BIN} --scene {scene}"))
            .await
            .unwrap_or_else(|e| panic!("start MuJoCo G1 driver ({scene}): {e}"));
        assert!(robot.hello().simulated);
        G1Bimanual.check_driver(robot.capabilities()).unwrap();
        let robot = Arc::new(robot);
        let (tx, events) = mpsc::unbounded_channel();
        let runner = Runner::new(robot.clone(), tx);
        Bench {
            robot,
            runner,
            events,
        }
    }

    async fn state(&self) -> Value {
        self.robot
            .observe("state", json!({}))
            .await
            .unwrap()
            .into_json()
            .unwrap()
    }

    async fn holding(&self, arm: Arm) -> Option<String> {
        let scene = tools::scene(&*self.robot).await.unwrap();
        scene.hand(arm).unwrap().holding.map(|(id, _)| id)
    }

    async fn refuse(&self, call: Call, why: &str) {
        let e = G1Bimanual
            .plan(&*self.robot, call)
            .await
            .unwrap_err()
            .to_string();
        assert!(e.contains(why), "{e}");
    }

    fn begin(&self, plan: efferent::skill::Plan) -> u64 {
        self.runner.start(self.runner.epoch(), plan).unwrap()
    }

    async fn done(&mut self, call: Call) {
        let what = format!("{call:?}");
        let plan = G1Bimanual.plan(&*self.robot, call).await.unwrap();
        let job = self.begin(plan);
        loop {
            let event = tokio::time::timeout(Duration::from_secs(90), self.events.recv())
                .await
                .unwrap_or_else(|_| panic!("{what} timed out"))
                .unwrap();
            if let Event::Ended { job: j, outcome } = event
                && j == job
            {
                self.runner.finish(job);
                assert!(
                    matches!(outcome, Outcome::Done { .. }),
                    "{what}: {outcome:?}"
                );
                return;
            }
        }
    }

    async fn wait_phase(&self, phase: &str) {
        let wait = async {
            while self.runner.phase().is_none_or(|(p, _)| p != phase) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        };
        tokio::time::timeout(Duration::from_secs(60), wait)
            .await
            .unwrap_or_else(|_| panic!("phase {phase} never started"));
    }
}

fn pos(state: &Value, pointer: &str) -> [f64; 3] {
    serde_json::from_value(state.pointer(pointer).unwrap().clone()).unwrap()
}

fn dist_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    1000.0 * (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

fn handover() -> Call {
    Call::Handover {
        from_arm: Arm::Left,
        to_arm: Arm::Right,
        pos: [0.18, 0.02, 0.14],
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched Unitree G1 assets (see docs/g1-sim.md)"]
async fn g1_bimanual_handover_closed_loop_with_a_mid_handover_stop() {
    let mut b = Bench::start("bimanual_handover").await;
    b.refuse(Call::OpenDrawer { arm: Arm::Right }, "no drawer")
        .await;
    b.done(Call::Pick {
        arm: Arm::Left,
        object_id: "parcel".into(),
        via_z: Some(0.14),
    })
    .await;
    assert_eq!(b.holding(Arm::Left).await.as_deref(), Some("parcel"));

    // Stop while the right hand comes in: both arms must hold, the left still holding the parcel.
    let plan = G1Bimanual.plan(&*b.robot, handover()).await.unwrap();
    b.begin(plan);
    b.wait_phase("approach").await;
    tokio::time::sleep(Duration::from_millis(600)).await;
    let stopped = b.runner.stop().await.unwrap();
    assert!(stopped.confirmed && !stopped.resumable, "{stopped:?}");
    assert_eq!(stopped.phase, "approach");
    let held = b.state().await;
    tokio::time::sleep(Duration::from_secs(1)).await;
    let later = b.state().await;
    for side in ["left", "right"] {
        let pointer = format!("/{side}/tcp/pos");
        let drift = dist_mm(pos(&held, &pointer), pos(&later, &pointer));
        assert!(drift < 0.1, "{side} drifted {drift:.4} mm after the stop");
    }
    let qd = later["qd"].as_array().unwrap();
    let fastest = qd
        .iter()
        .map(|v| v.as_f64().unwrap().abs())
        .fold(0.0, f64::max);
    assert!(fastest < 1e-3, "a joint still moves at {fastest} rad/s");
    assert_eq!(b.holding(Arm::Left).await.as_deref(), Some("parcel"));
    assert_eq!(b.holding(Arm::Right).await, None);
    eprintln!(
        "stopped in {:?} after {:?}; 1 s drift left {:.4} mm, right {:.4} mm",
        stopped.phase,
        stopped.progress,
        dist_mm(pos(&held, "/left/tcp/pos"), pos(&later, "/left/tcp/pos")),
        dist_mm(pos(&held, "/right/tcp/pos"), pos(&later, "/right/tcp/pos")),
    );
    b.runner.drain().await;

    // The person asks again: a fresh handover from where both arms are.
    b.done(handover()).await;
    assert_eq!(b.holding(Arm::Left).await, None);
    assert_eq!(b.holding(Arm::Right).await.as_deref(), Some("parcel"));

    b.done(Call::Place {
        arm: Arm::Right,
        pos: [0.14, -0.16, 0.04],
        via_z: Some(0.095),
    })
    .await;
    assert_eq!(b.holding(Arm::Right).await, None);
    let state = b.state().await;
    let parcel = state["objects"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["id"] == "parcel")
        .unwrap();
    let p = pos(parcel, "/pos");
    assert!(
        (0.11..=0.21).contains(&p[0]) && (-0.23..=-0.13).contains(&p[1]) && p[2] < 0.04,
        "parcel not resting in right_target: {p:?}"
    );
    b.done(Call::Home { arm: Arm::Right }).await;
    eprintln!("parcel at {p:?}");
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched Unitree G1 assets (see docs/g1-sim.md)"]
async fn g1_bimanual_opens_the_kitchen_drawer() {
    let mut b = Bench::start("drawer_kitchen").await;
    b.refuse(Call::OpenDrawer { arm: Arm::Left }, "left TCP y=")
        .await;
    b.done(Call::OpenDrawer { arm: Arm::Right }).await;
    tokio::time::sleep(Duration::from_secs(1)).await;
    let q = b.state().await["fixtures"][0]["q"].as_f64().unwrap();
    assert!(q > 0.45, "drawer at {q} rad");
    assert_eq!(b.holding(Arm::Right).await, None);
    b.refuse(Call::OpenDrawer { arm: Arm::Right }, "already open")
        .await;
    eprintln!("kitchen_drawer open at {q:.3} rad");
}
