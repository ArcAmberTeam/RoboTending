#[cfg(target_os = "linux")]
mod shutdown;
mod station;

#[derive(Clone, Copy)]
pub(super) enum Action {
    Start,
    Restart,
    Stop,
    Status,
}

pub(super) struct Outcome {
    pub code: u8,
    pub message: String,
}

pub(super) fn execute(action: Action) -> Result<Outcome, String> {
    let station = station::directory()?;
    if matches!(action, Action::Stop | Action::Restart) {
        #[cfg(target_os = "linux")]
        shutdown::stop(&station)?;
        #[cfg(not(target_os = "linux"))]
        return Err("Service shutdown requires a Linux station.".into());
    }
    match action {
        Action::Start | Action::Restart => {
            station::invoke(&station, "desktop-control.sh", "real-stack")
        }
        Action::Status => station::invoke(&station, "real-arm-control.sh", "status"),
        Action::Stop => Ok(Outcome {
            code: 0,
            message: String::new(),
        }),
    }
}
