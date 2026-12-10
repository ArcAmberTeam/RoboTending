use std::{
    env, fs,
    io::Read,
    path::PathBuf,
    process::{Command, Stdio},
    thread,
};

// Go owns deadlines and terminates the entire bridge process group on timeout.
// Keep subprocesses in that group and drain both streams to avoid pipe deadlocks.
fn capture(mut stream: impl Read) -> String {
    let mut retained = Vec::new();
    let mut buffer = [0; 4096];
    while let Ok(count) = stream.read(&mut buffer) {
        if count == 0 {
            break;
        }
        let remaining = 64 * 1024 - retained.len();
        retained.extend_from_slice(&buffer[..count.min(remaining)]);
    }
    String::from_utf8_lossy(&retained).trim().to_owned()
}

fn run(command: &mut Command) -> Result<String, String> {
    let mut child = command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|error| format!("Cannot start station command: {error}"))?;
    let stdout = child.stdout.take().expect("piped stdout");
    let stderr = child.stderr.take().expect("piped stderr");
    let output = thread::spawn(move || capture(stdout));
    let errors = thread::spawn(move || capture(stderr));
    let status = child.wait().map_err(|error| error.to_string())?;
    let output = output.join().map_err(|_| "Output reader failed")?;
    let errors = errors.join().map_err(|_| "Error reader failed")?;
    if status.success() {
        Ok(output)
    } else {
        Err(format!("Command failed ({status})\n{output}\n{errors}")
            .trim()
            .to_owned())
    }
}

fn workspace() -> Result<PathBuf, String> {
    env::var_os("ROBOTENDING_LEGACY_WORKSPACE")
        .map(PathBuf::from)
        .ok_or_else(|| "Set ROBOTENDING_LEGACY_WORKSPACE to rebotarm_ros2_mvp".into())
}

pub(super) fn execute(command: &str) -> Result<String, String> {
    match command {
        "handling" => {
            run(Command::new(workspace()?.join("desktop-control.sh")).arg("real-handling"))
        }
        "vision" => run(Command::new(workspace()?.join("desktop-control.sh")).arg("vision")),
        "observe" => {
            // Startup reads telemetry without upgrading an existing driver or
            // arming motors. The explicit enable path remains separate.
            run(Command::new(workspace()?.join("desktop-control.sh")).arg("real-monitor"))
        }
        "connect" => {
            // Prepare only the gateway and disarmed driver. Optional MoveIt,
            // camera and Arm 102 processes must not gate motor enablement.
            run(Command::new(workspace()?.join("desktop-control.sh")).arg("real-connect"))
        }
        "start" | "restart" | "stop" | "status" => {
            let binary = env::var_os("RT_CLI_BIN").unwrap_or_else(|| "rt".into());
            run(Command::new(binary).arg(command))
        }
        "ros" => {
            let environment = workspace()?.join("ros-environment.sh");
            // Arguments carry paths as data, including paths containing spaces.
            run(Command::new("bash").args(["-c",
                "source \"$1\" || exit; export ROS_DOMAIN_ID=43; exec ros2 node list --no-daemon --spin-time 2",
                "rt-system-bridge"]).arg(environment))
        }
        "system" => {
            let mut output = run(Command::new("uname").arg("-srm"))?;
            for (label, path) in [("Uptime", "/proc/uptime"), ("Memory", "/proc/meminfo")] {
                if let Ok(value) = fs::read_to_string(path) {
                    output.push_str(&format!(
                        "\n{label}\n{}",
                        value.lines().take(3).collect::<Vec<_>>().join("\n")
                    ));
                }
            }
            Ok(output)
        }
        _ => Err("Unsupported station command".into()),
    }
}
