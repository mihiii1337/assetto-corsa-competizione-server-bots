#![windows_subsystem = "windows"]
use assetto_corsa_competizione_server_bots::offline;
use std::ffi::OsStr;

fn main() -> eframe::Result<()> {
    let mut args = std::env::args_os().skip(1).peekable();
    let test = args.next_if(|s| s == OsStr::new("--self-test")).is_some();
    offline::run_cli(test, args)
}
