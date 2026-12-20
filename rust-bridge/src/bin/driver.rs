use std::{ffi::OsStr, io, process::ExitCode};

fn welcome() -> io::Result<Vec<u8>> {
    use io::Read;
    let mut data = Vec::new();
    io::stdin().lock().take(65536).read_to_end(&mut data)?;
    Ok(data)
}

fn assignment(mut args: impl Iterator<Item = std::ffi::OsString>) -> io::Result<()> {
    use misano_bridge::independent::Assignment;

    let Some(track) = args
        .next()
        .and_then(|v| v.into_string().ok())
        .filter(|_| args.next().is_none())
    else {
        return Err(io::Error::other("Use driver --assignment track_id."));
    };
    let assigned = Assignment::read(&welcome()?, &track).map_err(io::Error::other)?;
    println!("{}", serde_json::to_string(&assigned)?);
    Ok(())
}

fn run() -> io::Result<()> {
    let mut args = std::env::args_os().skip(1);
    match args.next().as_deref().and_then(OsStr::to_str) {
        Some("--check-pit-walls") => {
            misano_bridge::independent::check_pit_walls(&args.collect::<Vec<_>>())
        }
        Some("--field") => misano_bridge::independent::run(),
        #[cfg(windows)]
        Some("--record-height") => {
            misano_bridge::independent::record_height(&args.collect::<Vec<_>>())
        }
        #[cfg(windows)]
        Some("--record-layout") => {
            misano_bridge::independent::record_layout(&args.collect::<Vec<_>>())
        }
        #[cfg(windows)]
        Some("--record-sectors") => {
            misano_bridge::independent::record_sectors(&args.collect::<Vec<_>>())
        }
        Some("--import-practice") => {
            misano_bridge::independent::import_practice(&args.collect::<Vec<_>>())
        }
        Some("--import-height") => {
            misano_bridge::independent::import_height(&args.collect::<Vec<_>>())
        }
        Some("--assignment") => assignment(args),
        Some("--start-plan") => {
            let args: Vec<_> = args.collect();
            if args.len() != 2 && args.len() != 6 {
                return Err(io::Error::other(
                    "Use driver --start-plan track_id folder [--timing start_m first_m second_m].",
                ));
            }
            let plan = misano_bridge::independent::start_plan(&args, &welcome()?)?;
            println!("{}", serde_json::to_string(&plan)?);
            Ok(())
        }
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
                "Use driver --field, --check-pit-walls, --record-height, --record-layout, --record-sectors, --import-height, --import-practice, --assignment, --start-plan or --self-test."
            } else {
                "Use driver --field, --check-pit-walls, --import-height, --import-practice, --assignment, --start-plan or --self-test."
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
