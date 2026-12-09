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
