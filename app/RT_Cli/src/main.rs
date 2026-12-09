mod features;

use std::{env, process::ExitCode};

fn main() -> ExitCode {
    features::startup_management::run(env::args_os().skip(1)).unwrap_or_else(|err| {
        eprintln!("rt: {err}");
        ExitCode::FAILURE
    })
}
