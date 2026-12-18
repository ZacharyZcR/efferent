//! Run skills on the DDS backend without a model: `home` for both arms, then `pick <object>`, optionally
//! cancelled `--cancel-after <s>` into the pick. Simulator only.
//!
//!   cargo run --release --features dds --example dds_pick -- --urdf <g1_d_with_dex1_1.urdf> tangerine
//!
//! Vision mode (objects from the cameras): `--detector-cmd <cmd> [--example o=img.jpg]`, with frames from
//! teleimager (`--teleimager <host>`) and, for geometry from the calibration file instead of the launcher,
//! `--camera-calib <file> [--wrist-calib <file> --wrist-calib-urdf <urdf>]`.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::dds::{CameraCalib, open_simulator};
use efferent::driver::{Driver, Observation};
use efferent::log::Log;
use efferent::pack::g1d_supermarket::skills::{self as skill, Plan};
use efferent::robot::{Arm, SceneObject};
use efferent::runner::{Event, Runner};
use efferent::seeing::Seeing;
use efferent::vision::{self, ProcessDetector};
use serde_json::json;
use tokio::sync::mpsc;

#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let urdf = PathBuf::from(flag("--urdf").ok_or("--urdf <path>")?);
    let launcher = flag("--launcher").unwrap_or_else(|| "http://127.0.0.1:8090".into());
    let cancel_after: Option<f64> = flag("--cancel-after").and_then(|s| s.parse().ok());
    let object = args
        .last()
        .filter(|a| !a.starts_with("--") && !a.ends_with(".urdf"))
        .filter(|_| args.len() < 2 || !args[args.len() - 2].starts_with("--"))
        .cloned();
    let (calib, wrist, wrist_urdf) = (
        flag("--camera-calib"),
        flag("--wrist-calib"),
        flag("--wrist-calib-urdf"),
    );
    let calib = CameraCalib {
        file: calib.as_deref().map(Path::new),
        wrist: wrist
            .as_deref()
            .map(Path::new)
            .zip(wrist_urdf.as_deref().map(Path::new)),
    };

    let trace = Arc::new(
        Log::create(&PathBuf::from("runs/dds_pick-trace.jsonl")).map_err(|e| e.to_string())?,
    );
    let teleimager = flag("--teleimager");
    let robot = open_simulator(
        &launcher,
        teleimager.as_deref(),
        calib,
        1,
        "lo",
        &urdf,
        trace,
    )
    .await
    .map_err(|e| e.to_string())?;
    match flag("--detector-cmd") {
        None => run(Arc::new(robot), object, cancel_after).await,
        Some(cmd) => {
            let examples: Vec<String> = args
                .windows(2)
                .filter(|w| w[0] == "--example")
                .map(|w| w[1].clone())
                .collect();
            let detector =
                ProcessDetector::start(&cmd, Duration::from_secs(300), Duration::from_secs(30))
                    .await
                    .map_err(|e| e.to_string())?;
            let examples = vision::examples(&examples).map_err(|e| e.to_string())?;
            let seeing = Seeing::new(robot, detector, examples);
            run(Arc::new(seeing), object, cancel_after).await
        }
    }
}

async fn run<D: Driver + 'static>(
    robot: Arc<D>,
    object: Option<String>,
    cancel_after: Option<f64>,
) -> Result<(), String> {
    let state = robot
        .observe("state", json!({}))
        .await
        .and_then(Observation::into_json)
        .map_err(|e| e.to_string())?;
    println!("state: {state}");
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);

    let mut plans: Vec<Plan> = vec![
        skill::home(Arm::Left).unwrap(),
        skill::home(Arm::Right).unwrap(),
    ];
    if let Some(object) = &object {
        plans.push(
            skill::pick(&*robot, object)
                .await
                .map_err(|e| e.to_string())?,
        );
    }
    let last = plans.len() - 1;
    for (i, plan) in plans.into_iter().enumerate() {
        let job = runner
            .start(runner.epoch(), plan)
            .map_err(|e| e.to_string())?;
        let t0 = Instant::now();
        let cancel = cancel_after.filter(|_| i == last && object.is_some());
        loop {
            let wait = cancel.map_or(Duration::from_secs(600), |s| {
                Duration::from_secs_f64(s).saturating_sub(t0.elapsed())
            });
            match tokio::time::timeout(wait, rx.recv()).await {
                Ok(Some(Event::Ended { job: j, outcome })) if j == job => {
                    runner.finish(job);
                    println!(
                        "[{:7.2}] job {job} ended: {}",
                        t0.elapsed().as_secs_f64(),
                        serde_json::to_string(&outcome).unwrap()
                    );
                    break;
                }
                Ok(Some(e)) => {
                    println!("[{:7.2}] {e:?}", t0.elapsed().as_secs_f64());
                    if let (Event::Progress { status, .. }, Some(object)) = (&e, &object)
                        && status == "started"
                        && !robot.capabilities().supports_observation("locate")
                        && let Ok(obs) = robot.observe("find", json!({"query": object})).await
                        && let Ok(val) = obs.into_json()
                        && let Ok(found) = serde_json::from_value::<Vec<SceneObject>>(val)
                    {
                        let near: Vec<_> = found
                            .iter()
                            .take(2)
                            .map(|o| (&o.name, o.pos_base.map(|v| (v * 1e3).round() / 1e3)))
                            .collect();
                        println!("          {object}: {near:?}");
                    }
                }
                Ok(None) => return Err("runner closed".into()),
                Err(_) => {
                    let t = Instant::now();
                    let stopped = runner.stop().await;
                    println!(
                        "[{:7.2}] cancelled in {:.1} ms: {stopped:?}",
                        t0.elapsed().as_secs_f64(),
                        t.elapsed().as_secs_f64() * 1e3
                    );
                    tokio::time::sleep(Duration::from_secs(3)).await;
                    break;
                }
            }
        }
    }
    let state = robot
        .observe("state", json!({}))
        .await
        .and_then(Observation::into_json)
        .map_err(|e| e.to_string())?;
    println!("state: {state}");
    Ok(())
}
