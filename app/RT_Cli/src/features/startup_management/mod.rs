//! Station startup management.
mod business;
mod display;

use business::Action;
use std::{ffi::OsString, process::ExitCode};

fn perform(action: Action) -> ExitCode {
    match business::execute(action) {
        Ok(outcome) => {
            display::result(action, &outcome);
            ExitCode::from(outcome.code)
        }
        Err(err) => {
            display::error(&err);
            ExitCode::FAILURE
        }
    }
}

fn interactive() -> Result<ExitCode, String> {
    display::home();
    let mut status = perform(Action::Start);
    while let Some(choice) = display::selection().map_err(|err| err.to_string())? {
        if matches!(choice.as_str(), "q" | "Q") {
            break;
        }
        display::refresh();
        match choice.as_str() {
            "1" => display::help(),
            "2" => status = perform(Action::Restart),
            "3" => status = perform(Action::Stop),
            _ => display::invalid_choice(),
        }
    }
    Ok(status)
}

pub(crate) fn run(mut args: impl Iterator<Item = OsString>) -> Result<ExitCode, String> {
    let action = match args.next() {
        Some(value) => value,
        None => return interactive(),
    };
    let value = args.next();
    let code = match (action.to_str(), value.as_deref(), args.next()) {
        (Some("start"), None, None) => perform(Action::Start),
        (Some("restart"), None, None) => perform(Action::Restart),
        (Some("stop"), None, None) => perform(Action::Stop),
        (Some("set"), Some(value), None) if value == "1" => perform(Action::Start),
        (Some("status"), None, None) => perform(Action::Status),
        (Some("-h" | "--help"), None, None) => {
            display::usage();
            ExitCode::SUCCESS
        }
        _ => display::invalid_command(),
    };
    Ok(code)
}
