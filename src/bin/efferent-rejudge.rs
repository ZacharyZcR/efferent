//! Recompute verdicts from a recorded run, without starting a model or driver.

use clap::Parser;
use efferent::eval::rejudge;
use std::{path::PathBuf, process::ExitCode};

#[derive(Parser)]
#[command(version, about)]
struct Cli {
    /// Original Universal or RoomTidy run containing audit and physics logs.
    run_dir: PathBuf,
    /// New directory for verdicts and reports. Evidence stays in RUN_DIR.
    #[arg(long, value_name = "NEW_DIR")]
    out: PathBuf,
}

fn main() -> ExitCode {
    let args = match Cli::try_parse() {
        Ok(args) => args,
        Err(error) if !error.use_stderr() => error.exit(),
        Err(error) => {
            eprint!("{error}");
            return ExitCode::FAILURE;
        }
    };
    match rejudge::run(&args.run_dir, &args.out) {
        Ok(()) => {
            println!("{}", args.out.join("report.json").display());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("efferent-rejudge: {error}");
            ExitCode::FAILURE
        }
    }
}
