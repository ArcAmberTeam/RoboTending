//! Gracefully stop this workspace's ROS nodes, including ones started by the desktop.
use super::station;
use std::ffi::c_void;
use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::unix::fs::MetadataExt;
use std::os::unix::io::{AsRawFd, FromRawFd};
use std::path::Path;
use std::time::{Duration, Instant};

const SIGINT: i32 = 2;
const LOCK_EX: i32 = 2;
const LOCK_NB: i32 = 4;
const POLLIN: i16 = 1;

#[repr(C)]
struct PollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

extern "C" {
    fn flock(fd: i32, operation: i32) -> i32;
    fn pidfd_open(pid: i32, flags: u32) -> i32;
    fn pidfd_send_signal(fd: i32, signal: i32, info: *const c_void, flags: u32) -> i32;
    fn poll(fds: *mut PollFd, count: usize, timeout_ms: i32) -> i32;
}

fn startup_lock() -> Result<File, String> {
    let dir = station::state_dir()?;
    fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let file = OpenOptions::new()
        .create(true)
        .truncate(false)
        .write(true)
        .open(dir.join("start.lock"))
        .map_err(|e| e.to_string())?;
    let deadline = Instant::now() + Duration::from_secs(90);
    loop {
        // The desktop launcher takes the same flock. Dropping the file releases it.
        if unsafe { flock(file.as_raw_fd(), LOCK_EX | LOCK_NB) } == 0 {
            return Ok(file);
        }
        let err = io::Error::last_os_error();
        if err.kind() != io::ErrorKind::WouldBlock {
            return Err(err.to_string());
        }
        if Instant::now() >= deadline {
            return Err("Timed out waiting for station startup.".into());
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

fn module(proc: &Path, workspace: &Path, uid: u32) -> Option<(u8, &'static str)> {
    if fs::metadata(proc).ok()?.uid() != uid || fs::read_link(proc.join("cwd")).ok()? != workspace {
        return None;
    }
    let command = fs::read(proc.join("cmdline")).ok()?;
    let args: Vec<_> = command.split(|b| *b == 0).collect();
    let program = args.first()?.rsplit(|b| *b == b'/').next()?;
    if !program.starts_with(b"python3") {
        return None;
    }
    let script = args.get(1)?;
    let name = script.rsplit(|b| *b == b'/').next()?;
    let (order, module, domain) = match name {
        b"operator_gateway" => (0, "Operator gateway", "43"),
        b"real_arm102.py" | b"real_arm102" => (0, "Arm 102 follower", "43"),
        b"tag_tracking.py" | b"tag_tracking" if args.contains(&b"hardware:=true".as_slice()) => {
            (1, "Tag tracking", "43")
        }
        b"ros2"
            if args.get(2..5)
                == Some(&[
                    b"launch".as_slice(),
                    b"rebotarm_moveit_config",
                    b"real_moveit.launch.py",
                ]) =>
        {
            (2, "MoveIt", "43")
        }
        b"leader_bridge.py" | b"leader_bridge" => (3, "Arm 102 input", "42"),
        b"apriltag_node.py" | b"apriltag_node" => (4, "AprilTag camera", "42"),
        b"real_arm.py" | b"real_arm" => (5, "Arm driver", "43"),
        _ => return None,
    };
    let environment = fs::read(proc.join("environ")).ok()?;
    let expected = format!("ROS_DOMAIN_ID={domain}");
    environment
        .split(|b| *b == 0)
        .any(|v| v == expected.as_bytes())
        .then_some((order, module))
}

fn signal_and_wait(handle: &File, name: &str) -> Result<(), String> {
    let fd = handle.as_raw_fd();
    // A pidfd pins the process identity even if Linux recycles its numeric PID.
    if unsafe { pidfd_send_signal(fd, SIGINT, std::ptr::null(), 0) } < 0 {
        let err = io::Error::last_os_error();
        if err.raw_os_error() == Some(3) {
            return Ok(());
        } // ESRCH: already exited.
        return Err(format!("Cannot stop {name}: {err}"));
    }
    let mut wait = PollFd {
        fd,
        events: POLLIN,
        revents: 0,
    };
    let deadline = Instant::now() + Duration::from_secs(15);
    loop {
        let remaining = deadline
            .saturating_duration_since(Instant::now())
            .as_millis() as i32;
        let result = unsafe { poll(&mut wait, 1, remaining) };
        if result > 0 && wait.revents & POLLIN != 0 {
            return Ok(());
        }
        if result == 0 {
            return Err(format!("Timed out waiting for {name} to stop."));
        }
        let err = io::Error::last_os_error();
        if result > 0 || err.kind() != io::ErrorKind::Interrupted {
            return Err(format!("Cannot observe shutdown of {name}: {err}"));
        }
    }
}

pub(super) fn stop(workspace: &Path) -> Result<(), String> {
    let _lock = startup_lock()?;
    let workspace = workspace.canonicalize().map_err(|e| e.to_string())?;
    let uid = fs::metadata("/proc/self").map_err(|e| e.to_string())?.uid();
    let mut targets = Vec::new();
    for entry in fs::read_dir("/proc").map_err(|e| e.to_string())? {
        let entry = entry.map_err(|e| e.to_string())?;
        let pid = match entry.file_name().to_string_lossy().parse::<i32>() {
            Ok(pid) => pid,
            Err(_) => continue,
        };
        let proc = entry.path();
        if let Some(identity) = module(&proc, &workspace, uid) {
            let fd = unsafe { pidfd_open(pid, 0) };
            if fd < 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(3) {
                    continue;
                }
                return Err(format!(
                    "Cannot open process handle for {}: {err}",
                    identity.1
                ));
            }
            // pidfd_open returns a new, owned descriptor. Recheck after opening it.
            let handle = unsafe { File::from_raw_fd(fd) };
            if module(&proc, &workspace, uid) == Some(identity) {
                targets.push((identity, handle));
            }
        }
    }
    targets.sort_by_key(|(identity, _)| identity.0);
    for ((_, name), handle) in targets {
        signal_and_wait(&handle, name)?;
    }
    Ok(())
}
