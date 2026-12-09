use std::env;
use std::fs;
use std::io::Write;
use std::os::unix::fs::PermissionsExt;
use std::path::Path;
use std::process::{Command, Stdio};

fn cli(station: &Path) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_RT_Cli"));
    command.env("ROBOTENDING_LEGACY_WORKSPACE", station);
    command.env("XDG_STATE_HOME", station.join("state"));
    command
}

#[test]
fn routes_station_commands_and_propagates_startup_failure() {
    let station = env::temp_dir().join(format!("RT_Cli cli test {}", std::process::id()));
    fs::create_dir(&station).unwrap();
    for name in ["desktop-control.sh", "real-arm-control.sh"] {
        let script = station.join(name);
        fs::write(
            &script,
            r#"#!/bin/sh
printf '%s %s %s\n' "${0##*/}" "$#" "$*"
exit "${STUB_EXIT:-0}"
"#,
        )
        .unwrap();
        fs::set_permissions(script, fs::Permissions::from_mode(0o755)).unwrap();
    }

    for args in [&["start"][..], &["set", "1"][..]] {
        let output = cli(&station)
            .args(args)
            .env("STUB_EXIT", "0")
            .output()
            .unwrap();
        assert!(output.status.success());
        assert_eq!(
            String::from_utf8_lossy(&output.stdout).lines().next(),
            Some("desktop-control.sh 1 real-stack")
        );
    }
    let output = cli(&station)
        .arg("status")
        .env("STUB_EXIT", "0")
        .output()
        .unwrap();
    assert!(output.status.success());
    assert_eq!(output.stdout, b"real-arm-control.sh 1 status\n");

    let failed = cli(&station)
        .args(["set", "1"])
        .env("STUB_EXIT", "17")
        .output()
        .unwrap();
    assert_eq!(failed.status.code(), Some(17));
    assert!(failed.stdout.is_empty());
    assert_eq!(
        fs::read(station.join("state/rebotarm-desktop/rt-real-stack.log")).unwrap(),
        b"desktop-control.sh 1 real-stack\n"
    );

    let mut menu = cli(&station)
        .env("STUB_EXIT", "0")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    menu.stdin
        .take()
        .unwrap()
        .write_all(b"bad\n1\nq\n")
        .unwrap();
    let output = menu.wait_with_output().unwrap();
    assert!(output.status.success());
    let screen = String::from_utf8(output.stdout).unwrap();
    assert!(screen.replace('█', "").is_ascii());
    assert!(!screen.contains('\x1b'));
    assert!(screen.contains("1. Help\n2. Restart services\n3. Stop services"));
    assert!(screen.contains("sudo rt set 1"));
    assert_eq!(screen.matches("desktop-control.sh 1 real-stack").count(), 1);
    assert!(String::from_utf8_lossy(&output.stderr).contains("Enter 1, 2, 3, or q."));
    fs::remove_dir_all(station).unwrap();
}

#[test]
fn parses_arguments_before_accessing_the_station() {
    let missing = env::temp_dir().join(format!("RT_Cli-missing-{}", std::process::id()));
    assert!(cli(&missing)
        .arg("--help")
        .output()
        .unwrap()
        .status
        .success());
    for args in [
        &["unknown"][..],
        &["start", "extra"][..],
        &["set"][..],
        &["set", "0"][..],
        &["set", "1", "extra"][..],
    ] {
        assert_eq!(
            cli(&missing).args(args).output().unwrap().status.code(),
            Some(2)
        );
    }
    let failed = cli(&missing).output().unwrap();
    assert!(!failed.status.success());
    assert!(String::from_utf8_lossy(&failed.stderr).contains(missing.to_str().unwrap()));
}
