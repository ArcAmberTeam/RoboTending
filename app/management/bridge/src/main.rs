mod operator;
mod station;

use serde::{Deserialize, Serialize};
use std::{env, process::ExitCode};

#[derive(Deserialize, Serialize)]
struct Reply {
    ok: bool,
    output: String,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    data: Option<serde_json::Value>,
}

fn main() -> ExitCode {
    let arguments: Vec<String> = env::args().skip(1).collect();
    let result = match arguments.as_slice() {
        [command] if command == "operator" => operator::request(),
        [command] => station::execute(command).map(|output| Reply {
            ok: true,
            output,
            data: None,
        }),
        _ => Err("Expected one station command".into()),
    };
    let reply = match result {
        Ok(reply) => reply,
        Err(output) => Reply {
            ok: false,
            output,
            data: None,
        },
    };
    println!(
        "{}",
        serde_json::to_string(&reply).expect("serialize reply")
    );
    ExitCode::SUCCESS
}
