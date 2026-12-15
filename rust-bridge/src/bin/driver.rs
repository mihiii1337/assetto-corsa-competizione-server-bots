use std::{ffi::OsStr, io, process::ExitCode};

fn run() -> io::Result<()> {
    let mut args = std::env::args_os().skip(1);
    match args.next().as_deref().and_then(OsStr::to_str) {
        Some("--field") => misano_bridge::independent::run(),
        #[cfg(feature = "game")]
        Some("--self-test") => {
            println!("Native driver bridge {}", misano_bridge::bridge_version());
            Ok(())
        }
        #[cfg(feature = "game")]
        _ => misano_bridge::drive(),
        #[cfg(not(feature = "game"))]
        Some("--self-test") if args.next().is_none() => misano_bridge::independent::self_test(),
        #[cfg(not(feature = "game"))]
        _ => Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Use driver --field or driver --self-test.",
        )),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
