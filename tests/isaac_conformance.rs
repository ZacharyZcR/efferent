//! Live Isaac Sim conformance tests (ignored by default; require a running
//! `unitree_sim_isaaclab` launcher with the G1-D supermarket task, see
//! `docs/dds.md`). Both tests move the simulated robot.
//!
//! Run the launcher backend with:
//!   EFFERENT_ISAAC_URL=http://127.0.0.1:8090 \
//!   cargo test --test isaac_conformance -- --ignored --nocapture isaac_launcher
//!
//! Run the DDS backend (on the simulator's host: domain 1 on `lo` by default)
//! with:
//!   EFFERENT_ISAAC_URL=http://127.0.0.1:8090 EFFERENT_G1D_URDF=<g1_d_with_dex1_1.urdf> \
//!   cargo test --features dds --test isaac_conformance -- --ignored --nocapture dds_robot
//!
//! The suite's clock runs in robot time: Isaac Sim runs slower than real time,
//! so each `advance` sleeps its duration divided by the real-time factor that
//! the launcher's robot clock showed just before the suite. Every driver call
//! is printed with its wall-clock time and duration. The DDS
//! test drops the driver and waits out the launcher's 2 s writer window at the
//! end, so the arms can be handed back to the launcher afterwards.

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::Error;
use efferent::conformance::{self, CheckOutcome, ConformanceReport};
use efferent::driver::{Capabilities, Driver, Observation};
use efferent::robot::{GoalState, IsaacLauncher};
use serde_json::Value;

const ALL_CHECKS: [&str; 6] = [
    "unknown_goal_fails_closed",
    "unsupported_command_fails_closed",
    "cancel_confirms_hold",
    "cancel_hold_drift",
    "busy_or_braking_refuses_conflicts",
    "cancel_by_id_does_not_affect_other_goals",
];

fn launcher_url() -> String {
    std::env::var("EFFERENT_ISAAC_URL").expect(
        "set EFFERENT_ISAAC_URL to the launcher (e.g. http://127.0.0.1:8090); see the header of tests/isaac_conformance.rs",
    )
}

/// Prints every driver call with its start time since `t0` and its duration.
struct Timed<D> {
    inner: D,
    t0: Instant,
}

impl<D> Timed<D> {
    fn log<T: std::fmt::Debug, E: std::fmt::Display>(
        &self,
        at: Instant,
        call: String,
        result: &Result<T, E>,
    ) {
        let outcome = match result {
            Ok(v) => format!("ok {v:?}"),
            Err(e) => format!("err {e}"),
        };
        println!(
            "[{:9.3} s] {:7.1} ms  {call} -> {}",
            at.duration_since(self.t0).as_secs_f64(),
            at.elapsed().as_secs_f64() * 1e3,
            outcome.chars().take(240).collect::<String>(),
        );
    }
}

impl<D: Driver> Driver for Timed<D> {
    fn capabilities(&self) -> &Capabilities {
        self.inner.capabilities()
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        let at = Instant::now();
        let call = format!("start {command} {args}");
        let r = self.inner.start(command, args).await;
        self.log(at, call, &r);
        r
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let at = Instant::now();
        let r = self.inner.goal(id, wait).await;
        let shown = r.as_ref().map(|g| (&g.status, &g.message));
        self.log(at, format!("goal {id}"), &shown);
        r
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        let at = Instant::now();
        let r = self.inner.cancel_goal(id).await;
        self.log(at, format!("cancel_goal {id}"), &r);
        r
    }

    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        let at = Instant::now();
        let r = self.inner.observe(what, args).await;
        let shown = r.as_ref().map(|o| match o {
            Observation::Json(v) => v.pointer("/left/pos").unwrap_or(v).to_string(),
            _ => "(binary)".to_string(),
        });
        self.log(at, format!("observe {what}"), &shown);
        r
    }

    async fn alive(&self) -> Result<(), Error> {
        let at = Instant::now();
        let r = self.inner.alive().await;
        self.log(at, "alive".into(), &r);
        r
    }
}

fn timed<D>(inner: D) -> Arc<Timed<D>> {
    Arc::new(Timed {
        inner,
        t0: Instant::now(),
    })
}

/// The launcher's robot clock [ms] (`get_ee_pose`, read from rt/lowstate).
async fn tick_ms(http: &reqwest::Client, url: &str) -> u64 {
    let body: Value = http
        .post(format!("{url}/api/agent/call"))
        .json(&serde_json::json!({"name": "get_ee_pose", "arguments": {"target": "sim"}}))
        .send()
        .await
        .expect("launcher answers")
        .json()
        .await
        .expect("launcher answers JSON");
    body["data"]["tick_ms"]
        .as_u64()
        .expect("get_ee_pose tick_ms")
}

/// Robot time over wall time across two seconds.
async fn real_time_factor() -> f64 {
    let url = launcher_url();
    let http = reqwest::Client::builder().no_proxy().build().unwrap();
    let (t0, k0) = (Instant::now(), tick_ms(&http, &url).await);
    tokio::time::sleep(Duration::from_secs(2)).await;
    let k1 = tick_ms(&http, &url).await;
    let rtf = (k1 - k0) as f64 / 1e3 / t0.elapsed().as_secs_f64();
    assert!(
        rtf > 0.05,
        "the simulator's clock barely moves (real-time factor {rtf:.3})"
    );
    rtf
}

/// Run the whole suite in robot time and require exactly the `passed` checks to pass (the rest are skipped).
async fn run_suite<D: Driver>(name: &str, driver: Arc<Timed<D>>, passed: &[&str]) {
    driver.alive().await.expect("the simulator should be alive");
    let rtf = real_time_factor().await;
    println!("{name}: real-time factor {rtf:.3}");
    let t0 = Instant::now();
    let advance = move |dt: Duration| std::thread::sleep(dt.div_f64(rtf));
    let report: ConformanceReport = conformance::run_driver_suite(driver, advance).await;
    println!("{name}: suite took {:.2} s", t0.elapsed().as_secs_f64());
    for outcome in &report.outcomes {
        match outcome {
            CheckOutcome::Passed(check) => println!("PASS {check}"),
            CheckOutcome::Skipped { check, reason } => println!("SKIP {check}: {reason}"),
        }
    }
    assert_eq!(report.passed(), passed);
}

#[tokio::test]
#[ignore = "requires a running unitree_sim_isaaclab launcher (EFFERENT_ISAAC_URL, see docs/dds.md)"]
async fn isaac_launcher_conformance() {
    let launcher = IsaacLauncher::new(&launcher_url()).expect("launcher URL");
    // The launcher runs one move_ee goal for both arms, so it declares no independent probe.
    run_suite("launcher", timed(launcher), &ALL_CHECKS[..5]).await;
}

#[cfg(feature = "dds")]
#[tokio::test]
#[ignore = "requires the launcher and the simulator's DDS (EFFERENT_ISAAC_URL, EFFERENT_G1D_URDF, see docs/dds.md)"]
async fn dds_robot_conformance() {
    use efferent::dds::{self, CameraCalib};
    use efferent::log::Log;

    let urdf = std::env::var("EFFERENT_G1D_URDF")
        .expect("set EFFERENT_G1D_URDF to the simulator's g1_d_with_dex1_1.urdf");
    let domain: u32 = std::env::var("EFFERENT_DDS_DOMAIN")
        .map_or(1, |d| d.parse().expect("EFFERENT_DDS_DOMAIN is a number"));
    let iface = std::env::var("EFFERENT_DDS_IFACE").unwrap_or_else(|_| "lo".into());
    let trace_path = std::env::temp_dir().join("efferent-isaac-conformance-dds.jsonl");
    let trace = Arc::new(Log::create(&trace_path).expect("trace file"));
    println!("dds trace: {}", trace_path.display());

    let calib = CameraCalib {
        file: None,
        wrist: None,
    };
    let robot = dds::open(
        &launcher_url(),
        None,
        calib,
        domain,
        &iface,
        None,
        std::path::Path::new(&urdf),
        trace,
    )
    .await
    .expect("open the DDS driver");
    let robot = timed(robot);
    run_suite("dds", robot.clone(), &ALL_CHECKS).await;
    // The last reference: stop the fast loop. The launcher takes the arms back only after 2 s without our
    // rt/lowcmd.
    drop(robot);
    std::thread::sleep(Duration::from_millis(2500));
}
