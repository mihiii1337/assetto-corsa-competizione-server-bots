fn main() -> std::process::ExitCode {
    if std::env::args_os().nth(1).as_deref() == Some(std::ffi::OsStr::new("--self-test")) {
        println!("Native driver bridge {}", misano_bridge::bridge_version());
        return std::process::ExitCode::SUCCESS;
    }
    match misano_bridge::drive() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            std::process::ExitCode::FAILURE
        }
    }
}
