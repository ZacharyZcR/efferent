//! One pick on the launcher backend without a model, objects from the simulator (`truth`) or the cameras
//! (`vision`): plan with the pick skill, run it, print every event and the outcome as one JSON line at the end.
//! The caller resets the scene and judges the result. Simulator only.
//!
//!   cargo run --release --example pick_trial -- --launcher http://127.0.0.1:8090 truth apple
//!   cargo run --release --example pick_trial -- --objects vision --detector-cmd "python3 tools/detector/owlv2.py" \
//!       [--example tangerine=tangerine.jpg] vision tangerine

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::pack::g1d_supermarket::skills as skill;
use efferent::robot::{IsaacLauncher, Robot};
use efferent::runner::{Event, Runner};
use efferent::seeing::Seeing;
use efferent::vision::{self, ProcessDetector};
use serde_json::json;
use tokio::sync::mpsc;

async fn pick<R: Robot>(robot: Arc<R>, object: &str) -> serde_json::Value {
    let t0 = Instant::now();
    let plan = match skill::pick(&*robot, object).await {
        Ok(p) => p,
        Err(e) => return json!({"planned": false, "error": e.to_string()}),
    };
    println!("{}", plan.describe());
    let (tx, mut rx) = mpsc::unbounded_channel();
    let driver = Arc::new(efferent::driver::LegacyRobotAdapter::g1d(
        robot, "launcher", true,
    ));
    let runner = Runner::new(driver, tx);
    let job = match runner.start(runner.epoch(), plan) {
        Ok(j) => j,
        Err(e) => return json!({"planned": true, "started": false, "error": e.to_string()}),
    };
    while let Ok(Some(e)) = tokio::time::timeout(Duration::from_secs(900), rx.recv()).await {
        match e {
            Event::Ended { job: j, outcome } if j == job => {
                runner.finish(job);
                return json!({"planned": true, "outcome": outcome, "s": t0.elapsed().as_secs_f64()});
            }
            e => println!("[{:7.2}] {e:?}", t0.elapsed().as_secs_f64()),
        }
    }
    json!({"planned": true, "error": "no end within 900 s"})
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let launcher = flag("--launcher").unwrap_or_else(|| "http://127.0.0.1:8090".into());
    let examples: Vec<String> = args
        .iter()
        .enumerate()
        .filter(|(i, a)| *i > 0 && args[i - 1] == "--example" && a.contains('='))
        .map(|(_, a)| a.clone())
        .collect();
    let [.., mode, object] = args.as_slice() else {
        return Err("usage: pick_trial [--launcher URL] [--detector-cmd CMD] [--example o=img] truth|vision <object>".into());
    };
    let robot = IsaacLauncher::new(&launcher).map_err(|e| e.to_string())?;
    let result = match mode.as_str() {
        "truth" => pick(Arc::new(robot), object).await,
        "vision" => {
            let cmd = flag("--detector-cmd").ok_or("vision needs --detector-cmd")?;
            let detector =
                ProcessDetector::start(&cmd, Duration::from_secs(300), Duration::from_secs(30))
                    .await
                    .map_err(|e| e.to_string())?;
            let examples = vision::examples(&examples).map_err(|e| e.to_string())?;
            pick(Arc::new(Seeing::new(robot, detector, examples)), object).await
        }
        _ => return Err("mode: truth or vision".into()),
    };
    println!("RESULT {result}");
    Ok(())
}
