//! Compile measured geometry only. Do not copy files or recursively scan the input directory.
use assetto_corsa_competizione_server_bots::catalog::{LIMIT, MAGIC};
use flate2::{write::ZlibEncoder, Compression};
use misano_bridge::independent::{circuit_files, compile_layout, validate_layout};
use sha2::{Digest, Sha256};
use std::{
    env,
    fs::OpenOptions,
    io::{self, Write},
    path::PathBuf,
};

fn main() -> io::Result<()> {
    let args: Vec<PathBuf> = env::args_os().skip(1).map(PathBuf::from).collect();
    let [folder, output] = args.as_slice() else {
        return Err(io::Error::other(
            "Supply the circuit folder and a new pack path.",
        ));
    };
    let mut pack = MAGIC.to_vec();
    for &(id, _) in circuit_files() {
        let raw = compile_layout(id, folder).map_err(|e| io::Error::other(format!("{id} {e}")))?;
        validate_layout(id, &raw)?;
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::best());
        encoder.write_all(&raw)?;
        let data = encoder.finish()?;
        if data.len() > LIMIT || raw.len() > LIMIT {
            return Err(io::Error::other("Layout too large."));
        }
        let key = Sha256::digest(id.as_bytes());
        pack.extend_from_slice(&key);
        pack.extend_from_slice(&(data.len() as u32).to_le_bytes());
        pack.extend_from_slice(
            &Sha256::new()
                .chain_update(key)
                .chain_update(&data)
                .finalize(),
        );
        pack.extend_from_slice(&data);
    }
    OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(output)?
        .write_all(&pack)?;
    println!(
        "Compiled {} circuits in {} bytes.",
        circuit_files().len(),
        pack.len()
    );
    Ok(())
}
