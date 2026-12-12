use std::{
    fs,
    io::{BufRead, BufReader, Write},
    os::unix::net::UnixListener,
    process::{Command, Stdio},
    thread,
};

#[test]
fn operator_roundtrip_preserves_structured_data() {
    let path = std::env::temp_dir().join(format!("rt-operator-{}.sock", std::process::id()));
    let listener = UnixListener::bind(&path).unwrap();
    let server = thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        let mut request = String::new();
        BufReader::new(stream.try_clone().unwrap())
            .read_line(&mut request)
            .unwrap();
        let value: serde_json::Value = serde_json::from_str(&request).unwrap();
        assert_eq!(value["action"], "target");
        assert_eq!(value["id"], 2);
        writeln!(
            stream,
            "{{\"ok\":true,\"output\":\"\",\"data\":{{\"accepted\":true}}}}"
        )
        .unwrap();
    });
    let mut child = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
        .arg("operator")
        .env("RT_OPERATOR_SOCKET", &path)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(b"{\n\"action\":\"target\",\"family\":\"25h9\",\"id\":2\n}")
        .unwrap();
    let output = child.wait_with_output().unwrap();
    let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(reply["data"]["accepted"], true);
    server.join().unwrap();
    fs::remove_file(path).unwrap();
}

#[test]
fn rejects_unlisted_operator_actions_before_connecting() {
    let mut child = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
        .arg("operator")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(b"{\"action\":\"shell\"}")
        .unwrap();
    let output = child.wait_with_output().unwrap();
    let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(reply["ok"], false);
    assert_eq!(reply["output"], "Unsupported operator action");
}

#[test]
fn can_actions_use_the_same_ros_socket_and_preserve_selection() {
    for (index, action) in [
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
        "cycle_prepare",
        "cycle_begin",
        "cycle_stop",
        "cycle_state",
        "cycle_reset",
    ]
    .iter()
    .enumerate()
    {
        let path = std::env::temp_dir().join(format!("rt-can-{}-{index}.sock", std::process::id()));
        let listener = UnixListener::bind(&path).unwrap();
        let request = serde_json::json!({"action": action, "interface": "socketcan:can0", "camera": "/dev/video0", "enabled": true, "resolution": "720p"});
        let expected = request.clone();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut line = String::new();
            BufReader::new(stream.try_clone().unwrap())
                .read_line(&mut line)
                .unwrap();
            assert_eq!(
                serde_json::from_str::<serde_json::Value>(&line).unwrap(),
                expected
            );
            writeln!(
                stream,
                "{}",
                serde_json::json!({"ok":true,"output":"","data":{"selected":"socketcan:can0"}})
            )
            .unwrap();
        });
        let mut child = Command::new(env!("CARGO_BIN_EXE_rt-system-bridge"))
            .arg("operator")
            .env("RT_OPERATOR_SOCKET", &path)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        child
            .stdin
            .take()
            .unwrap()
            .write_all(request.to_string().as_bytes())
            .unwrap();
        let output = child.wait_with_output().unwrap();
        let reply: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        assert_eq!(reply["data"]["selected"], "socketcan:can0");
        server.join().unwrap();
        fs::remove_file(path).unwrap();
    }
}
