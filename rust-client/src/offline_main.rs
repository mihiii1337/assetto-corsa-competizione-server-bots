#![windows_subsystem = "windows"]
use assetto_corsa_competizione_server_bots::offline;

fn main() -> eframe::Result<()> {
    if std::env::args().nth(1).as_deref() == Some("--self-test") {
        if offline::self_test().is_err() {
            std::process::exit(1);
        }
        return Ok(());
    }
    offline::run()
}
