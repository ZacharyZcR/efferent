//! Standalone external driver checks, without a model, pack or session.

use std::sync::Arc;
use std::time::Instant;

use efferent::conformance::{CheckOutcome, ConformanceReport, run_driver_suite};
use efferent::driver::Driver;
use efferent::ext::ExtRobot;
use serde::Serialize;

#[derive(Serialize)]
struct Check {
    check: &'static str,
    status: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    reason: Option<String>,
}

impl From<CheckOutcome> for Check {
    fn from(outcome: CheckOutcome) -> Self {
        match outcome {
            CheckOutcome::Passed(check) => Self {
                check,
                status: "PASS",
                reason: None,
            },
            CheckOutcome::Skipped { check, reason } => Self {
                check,
                status: "SKIP",
                reason: Some(reason.into()),
            },
        }
    }
}

async fn suite(driver: Arc<ExtRobot>) -> Result<ConformanceReport, String> {
    // The suite asserts invariants and advances a synchronous clock. Isolate
    // it so wall-clock waits never stall the current-thread heartbeat.
    let hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(|_| {}));
    let result = tokio::task::spawn_blocking(move || {
        tokio::runtime::Handle::current().block_on(run_driver_suite(driver, std::thread::sleep))
    })
    .await;
    std::panic::set_hook(hook);
    result.map_err(|err| {
        let Ok(payload) = err.try_into_panic() else {
            return "suite cancelled".into();
        };
        if let Some(msg) = payload.downcast_ref::<String>() {
            return msg.clone();
        }
        payload
            .downcast_ref::<&str>()
            .copied()
            .unwrap_or("suite panicked")
            .into()
    })
}

async fn verify(command: &str, checks: &mut Vec<Check>) -> Result<(), (&'static str, String)> {
    let driver = Arc::new(
        ExtRobot::start(command)
            .await
            .map_err(|e| ("hello", e.to_string()))?,
    );
    driver.alive().await.map_err(|e| ("alive", e.to_string()))?;
    checks.push(CheckOutcome::Passed("hello").into());
    let report = suite(driver.clone())
        .await
        .map_err(|e| ("driver_suite", e))?;
    checks.extend(report.outcomes.into_iter().map(Check::from));
    let stop = driver
        .check_deadman()
        .await
        .map_err(|e| ("deadman", e.to_string()))?;
    checks.push(CheckOutcome::Passed("deadman_latch").into());
    checks.push(stop.into());
    Ok(())
}

pub async fn run(command: &str, json: bool) -> bool {
    let start = Instant::now();
    let mut checks = Vec::new();
    let result = verify(command, &mut checks).await;
    let elapsed_ms = start.elapsed().as_millis();
    if let Err((check, reason)) = &result {
        checks.push(Check {
            check,
            status: "FAIL",
            reason: Some(reason.clone()),
        });
    }
    if json {
        println!(
            "{}",
            serde_json::json!({"checks": checks, "elapsed_ms": elapsed_ms})
        );
    } else {
        for Check {
            check,
            status,
            reason,
        } in checks
        {
            print!("{status} {check}");
            if let Some(reason) = reason {
                print!("  {reason}");
            }
            println!();
        }
        println!("Elapsed {elapsed_ms} ms");
    }
    result.is_ok()
}
