use std::{fs, os::unix::fs::PermissionsExt, process::Command};

#[test]
fn routes_only_supported_commands_and_preserves_failures() {
    let directory = std::env::temp_dir().join(format!("rt bridge test {}", std::process::id()));
    fs::create_dir_all(&directory).unwrap();
    let fake_cli = directory.join("fake cli");
    fs::write(
        &fake_cli,
        "#!/bin/sh\nprintf '%s' \"$1\"\nexit \"${STUB_EXIT:-0}\"\n",
    )
    .unwrap();
    fs::set_permissions(&fake_cli, fs::Permissions::from_mode(0o700)).unwrap();
    for action in ["start", "restart", "stop", "status"] {
        let output = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
            .env("RT_CLI_BIN", &fake_cli)
            .arg(action)
            .output()
            .unwrap();
        let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["output"], action);
    }
    for args in [vec!["shell"], vec!["start", "extra"], vec![]] {
        let output = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
            .args(args)
            .output()
            .unwrap();
        let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        assert_eq!(reply["ok"], false);
    }
    let output = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
        .env("RT_CLI_BIN", &fake_cli)
        .env("STUB_EXIT", "17")
        .arg("start")
        .output()
        .unwrap();
    let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(reply["ok"], false);
    assert!(reply["output"].as_str().unwrap().contains("17"));
    fs::remove_dir_all(directory).unwrap();
}

#[test]
fn connection_prepares_only_the_selected_workspace_and_propagates_failure() {
    let directory = std::env::temp_dir().join(format!("rt connect test {}", std::process::id()));
    fs::create_dir_all(&directory).unwrap();
    let launcher = directory.join("desktop-control.sh");
    fs::write(
        &launcher,
        "#!/bin/sh\nprintf '%s %s' \"$#\" \"$1\"\nexit \"${STUB_EXIT:-0}\"\n",
    )
    .unwrap();
    fs::set_permissions(launcher, fs::Permissions::from_mode(0o700)).unwrap();
    for (action, launcher_action, exit) in [
        ("connect", "real-connect", "0"),
        ("handling", "real-handling", "0"),
        ("connect", "real-connect", "17"),
        ("observe", "real-monitor", "0"),
        ("observe", "real-monitor", "17"),
        ("vision", "vision", "0"),
        ("vision", "vision", "17"),
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
            .env("ROBOTENDING_LEGACY_WORKSPACE", &directory)
            .env("RT_CLI_BIN", "/must/not/start/the/whole/station")
            .env("STUB_EXIT", exit)
            .arg(action)
            .output()
            .unwrap();
        let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        assert_eq!(reply["ok"], exit == "0");
        assert!(reply["output"]
            .as_str()
            .unwrap()
            .contains(&format!("1 {launcher_action}")));
        if exit != "0" {
            assert!(reply["output"].as_str().unwrap().contains("17"));
        }
    }
    fs::remove_dir_all(directory).unwrap();
}
