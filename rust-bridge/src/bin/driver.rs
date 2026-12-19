use std::{ffi::OsStr, io, process::ExitCode};

fn assignment(mut args: impl Iterator<Item = std::ffi::OsString>) -> io::Result<()> {
    use io::Read;
    use misano_bridge::independent::Assignment;

    let Some(track) = args
        .next()
        .and_then(|v| v.into_string().ok())
        .filter(|_| args.next().is_none())
    else {
        return Err(io::Error::other("Use driver --assignment track_id."));
    };
    let mut data = Vec::new();
    io::stdin().lock().take(65536).read_to_end(&mut data)?;
    let assigned = Assignment::read(&data, &track).map_err(io::Error::other)?;
    println!("{}", serde_json::to_string(&assigned)?);
    Ok(())
}

fn run() -> io::Result<()> {
    let mut args = std::env::args_os().skip(1);
    match args.next().as_deref().and_then(OsStr::to_str) {
        Some("--field") => misano_bridge::independent::run(),
        #[cfg(windows)]
        Some("--record-height") => {
            misano_bridge::independent::record_height(&args.collect::<Vec<_>>())
        }
        #[cfg(windows)]
        Some("--record-layout") => {
            misano_bridge::independent::record_layout(&args.collect::<Vec<_>>())
        }
        Some("--import-height") => {
            misano_bridge::independent::import_height(&args.collect::<Vec<_>>())
        }
        Some("--assignment") => assignment(args),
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
            if cfg!(windows) {
                "Use driver --field, --record-height, --record-layout, --import-height, --assignment or --self-test."
            } else {
                "Use driver --field, --import-height, --assignment or --self-test."
            },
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
