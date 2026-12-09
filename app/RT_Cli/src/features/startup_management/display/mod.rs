use super::business::{Action, Outcome};
use std::io::{self, Write};
use std::os::unix::io::AsRawFd;
use std::process::ExitCode;
const BANNER: &str = include_str!("banner.txt");

extern "C" {
    fn isatty(fd: i32) -> i32;
}

fn terminal_output() -> bool {
    // isatty only inspects the borrowed stdout descriptor.
    let is_terminal = unsafe { isatty(io::stdout().as_raw_fd()) == 1 };
    is_terminal && std::env::var_os("TERM").as_deref() != Some(std::ffi::OsStr::new("dumb"))
}

fn banner() {
    let color = terminal_output() && std::env::var_os("NO_COLOR").is_none();
    for line in BANNER.lines() {
        let (rt, cli) = line
            .split_once('|')
            .expect("Banner row must contain Rt and Cli");
        if color {
            println!("\x1b[38;2;247;147;30m{rt}  \x1b[38;2;33;150;243m{cli}\x1b[0m");
        } else {
            println!("{rt}  {cli}");
        }
    }
    println!();
}

fn menu() {
    println!("1. Help\n2. Restart services\n3. Stop services");
}

pub(super) fn help() {
    println!("rt             Start services and open the menu\nsudo rt set 1  Start all station modules\nrt start       Start all station modules\nrt restart     Restart station services\nrt stop        Stop station services\nrt status      Show the current drive mode\nrt --help      Show this help\n\nEnter q to leave the menu.");
}

pub(super) fn selection() -> io::Result<Option<String>> {
    print!("Select [1-3, q to quit]: ");
    io::stdout().flush()?;
    let mut input = String::new();
    Ok((io::stdin().read_line(&mut input)? != 0).then(|| input.trim().to_owned()))
}

pub(super) fn home() {
    if terminal_output() {
        print!("\x1b[2J\x1b[H");
    }
    banner();
    menu();
    let _ = io::stdout().flush();
}

pub(super) fn refresh() {
    if terminal_output() {
        home();
    }
}

pub(super) fn usage() {
    home();
    help();
}

pub(super) fn invalid_command() -> ExitCode {
    eprintln!("Invalid command. Run rt --help for usage.");
    ExitCode::from(2)
}

pub(super) fn invalid_choice() {
    eprintln!("Enter 1, 2, 3, or q.");
}

pub(super) fn error(message: &str) {
    eprintln!("rt: {message}");
}

pub(super) fn result(action: Action, outcome: &Outcome) {
    if outcome.code != 0 {
        error(&outcome.message);
        return;
    }
    if !outcome.message.is_empty() {
        println!("{}", outcome.message);
    }
    match action {
        Action::Start => println!("Services started."),
        Action::Restart => println!("Services restarted."),
        Action::Stop => println!("Services stopped."),
        Action::Status => (),
    }
}
