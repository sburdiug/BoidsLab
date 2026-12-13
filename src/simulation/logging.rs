use std::{
    fmt,
    io::{self, Write},
    sync::{
        OnceLock,
        atomic::{AtomicU64, Ordering},
    },
};

#[derive(Clone, Copy, PartialEq, PartialOrd)]
pub(super) enum Level {
    Off,
    Events,
    Debug,
    Trace,
}

pub(super) fn enabled(level: Level) -> bool {
    static FILTER: OnceLock<Level> = OnceLock::new();
    *FILTER.get_or_init(|| match std::env::var("BOIDSLAB_LOG").as_deref() {
        Ok("events") => Level::Events,
        Ok("debug") => Level::Debug,
        Ok("trace") => Level::Trace,
        _ => Level::Off,
    }) >= level
}

pub(super) fn next_world_id() -> u64 {
    static NEXT_ID: AtomicU64 = AtomicU64::new(1);
    NEXT_ID.fetch_add(1, Ordering::Relaxed)
}

pub(super) fn write(level: &str, world: u64, message: fmt::Arguments<'_>) {
    // A disconnected log sink must never interrupt the simulation.
    let _ = writeln!(
        io::stderr().lock(),
        "boidslab level={level} world={world} {message}"
    );
}

macro_rules! core_log {
    ($level:ident, $world:expr, $($message:tt)*) => {
        if super::logging::enabled(super::logging::Level::$level) {
            super::logging::write(stringify!($level), $world.log_id, format_args!($($message)*));
        }
    };
}

pub(super) use core_log;
