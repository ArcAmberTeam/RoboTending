use crate::Reply;
use std::{
    env,
    io::{self, BufRead, BufReader, Read, Write},
    os::unix::net::UnixStream,
    path::PathBuf,
    time::Duration,
};

pub(super) fn request() -> Result<Reply, String> {
    let mut input = String::new();
    io::stdin()
        .take(4097)
        .read_to_string(&mut input)
        .map_err(|e| e.to_string())?;
    if input.len() > 4096 {
        return Err("Operator request is too large".into());
    }
    let value: serde_json::Value = serde_json::from_str(&input).map_err(|e| e.to_string())?;
    let action = value.get("action").and_then(|v| v.as_str()).unwrap_or("");
    if ![
        "state",
        "cycle_prepare",
        "cycle_begin",
        "cycle_stop",
        "cycle_state",
        "cycle_reset",
        "can_list",
        "can_select",
        "camera_list",
        "camera_select",
        "camera_resolutions",
        "camera_resolution",
        "camera_frame",
        "vision_state",
        "camera_view_set",
        "calibration_state",
        "calibration_begin",
        "calibration_preview",
        "calibration_save",
        "yolo_enable",
        "enable",
        "disable",
        "hold",
        "return_zero",
        "snapshot",
        "rviz_mode",
        "tag",
        "approach",
        "arm102",
        "zero",
        "undo",
        "target",
        "speed",
        "open_rviz",
        "detach",
    ]
    .contains(&action)
    {
        return Err("Unsupported operator action".into());
    }
    let socket = match env::var_os("RT_OPERATOR_SOCKET") {
        Some(path) => PathBuf::from(path),
        None => {
            let state = env::var_os("XDG_STATE_HOME")
                .map(PathBuf::from)
                .or_else(|| {
                    env::var_os("HOME").map(|home| PathBuf::from(home).join(".local/state"))
                })
                .ok_or("Cannot locate operator state directory")?;
            state.join("rebotarm-desktop/operator.sock")
        }
    };
    let mut stream = UnixStream::connect(&socket)
        .map_err(|e| format!("ROS operator unavailable at {}: {e}", socket.display()))?;
    stream
        .set_read_timeout(Some(Duration::from_secs(4)))
        .map_err(|e| e.to_string())?;
    stream
        .set_write_timeout(Some(Duration::from_secs(4)))
        .map_err(|e| e.to_string())?;
    // Reserialize to a single frame, never forward embedded newlines as commands.
    writeln!(stream, "{}", value).map_err(|e| e.to_string())?;
    let mut response = String::new();
    BufReader::new(stream)
        .take(2 * 1024 * 1024)
        .read_line(&mut response)
        .map_err(|e| e.to_string())?;
    serde_json::from_str(&response).map_err(|e| format!("Invalid operator response: {e}"))
}
