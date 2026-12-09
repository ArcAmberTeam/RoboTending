use super::Outcome;
use std::env;
use std::fs;
use std::os::unix::process::ExitStatusExt;
use std::path::{Path, PathBuf};
use std::process::Command;

pub(super) fn directory() -> Result<PathBuf, String> {
    if let Some(path) = env::var_os("ROBOTENDING_LEGACY_WORKSPACE").filter(|p| !p.is_empty()) {
        let path = PathBuf::from(path);
        return path
            .canonicalize()
            .map_err(|err| format!("Cannot access workspace {}: {err}", path.display()));
    }
    for location in [env::current_exe(), env::current_dir()]
        .into_iter()
        .flatten()
    {
        for parent in location.ancestors() {
            let station = parent.join("rebotarm_ros2_mvp");
            if station.join("desktop-control.sh").is_file() {
                return Ok(station);
            }
        }
    }
    Err("Station workspace not found. Set ROBOTENDING_LEGACY_WORKSPACE to the rebotarm_ros2_mvp directory.".into())
}

pub(super) fn state_dir() -> Result<PathBuf, String> {
    env::var_os("XDG_STATE_HOME")
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .or_else(|| env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/state")))
        .map(|p| p.join("rebotarm-desktop"))
        .ok_or_else(|| "Cannot locate the station state directory.".into())
}

pub(super) fn invoke(station: &Path, script: &str, argument: &str) -> Result<Outcome, String> {
    let launcher = station.join(script);
    let output = Command::new(&launcher)
        .arg(argument)
        .env("ROBOTENDING_LEGACY_WORKSPACE", station)
        .output()
        .map_err(|err| format!("Cannot run {}: {err}", launcher.display()))?;
    let status = output.status;
    let code = status
        .code()
        .unwrap_or_else(|| 128 + status.signal().unwrap_or(1));
    let message = if status.success() {
        String::from_utf8_lossy(&output.stdout)
            .trim_end()
            .to_owned()
    } else {
        let mut message = format!("{script} {argument} failed (exit {code}).");
        if let Ok(dir) = state_dir() {
            let log = dir.join(format!("rt-{argument}.log"));
            if fs::create_dir_all(&dir)
                .and_then(|_| fs::write(&log, [output.stdout, output.stderr].concat()))
                .is_ok()
            {
                message.push_str(&format!(" See {}.", log.display()));
            }
        }
        message
    };
    Ok(Outcome {
        code: code as u8,
        message,
    })
}
