//! Replace a local snapshot after closing the writer. A Windows reader may
//! temporarily deny deletion while opening the previous snapshot.
pub fn replace(
    from: impl AsRef<std::path::Path>,
    to: impl AsRef<std::path::Path>,
) -> std::io::Result<()> {
    for delay in [2, 4, 8, 16, 32, 64] {
        match std::fs::rename(from.as_ref(), to.as_ref()) {
            Err(e) if matches!(e.raw_os_error(), Some(5 | 32 | 33)) => {
                std::thread::sleep(std::time::Duration::from_millis(delay));
            }
            done => return done,
        }
    }
    std::fs::rename(from, to)
}
