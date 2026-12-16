#![windows_subsystem = "windows"]
use assetto_corsa_competizione_server_bots::offline;
use std::{ffi::OsStr, path::PathBuf};

fn main() -> eframe::Result<()> {
    let mut args = std::env::args_os().skip(1).peekable();
    let test = args.next_if(|s| s == OsStr::new("--self-test")).is_some();
    let map = if let Some(flag) = args.next() {
        let Some(path) = args.next().map(PathBuf::from) else {
            std::process::exit(2);
        };
        if flag != "--map"
            || args.next().is_some()
            || !path
                .extension()
                .is_some_and(|s| s.eq_ignore_ascii_case("json"))
        {
            std::process::exit(2);
        }
        Some(path)
    } else {
        None
    };
    if test {
        let check = map
            .as_deref()
            .map_or_else(offline::self_test, offline::check_map);
        if check.is_err() {
            std::process::exit(1);
        }
        return Ok(());
    }
    offline::run_with_map(map)
}
