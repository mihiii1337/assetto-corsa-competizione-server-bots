//! Load one circuit from the same private binary index as the launcher.
use super::{reference_files, Circuit};
use std::{env, fs, io, path::PathBuf, sync::OnceLock};

fn select(index: &[u8], track: Circuit) -> io::Result<&[u8]> {
    let pack = reference_files::index(index)?
        .get(&track)
        .copied()
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "Circuit is not in the pack"))?;
    reference_files::check_entry(track, pack)?;
    Ok(pack)
}

pub(super) fn profile() -> Option<(PathBuf, Circuit)> {
    let file = env::var_os("ACC_BOT_TEST_PACK");
    let id = env::var_os("ACC_BOT_TEST_PACK_TRACK");
    if file.is_none() && id.is_none() {
        return None;
    }
    assert!(
        env::var_os("ACC_BOT_TEST_PROFILE").is_none(),
        "Select a profile folder or a pack, not both"
    );
    let track = id
        .as_deref()
        .and_then(|s| s.to_str())
        .and_then(Circuit::from_id)
        .expect("Set ACC_BOT_TEST_PACK_TRACK to the circuit ID");
    assert_ne!(track, Circuit::Misano, "Use the legacy Misano tests");
    let path = PathBuf::from(file.expect("Set ACC_BOT_TEST_PACK"));
    // The worker can mount only one pack. A test filter can select several
    // driving tests for the same circuit in this process.
    static SOURCE: OnceLock<(PathBuf, Circuit)> = OnceLock::new();
    let source = SOURCE.get_or_init(|| {
        let data = fs::read(&path).expect("Read the local reference index");
        let pack = select(&data, track).expect("Check the circuit in the reference index");
        reference_files::mount(pack).expect("Mount the reference pack");
        (path.clone(), track)
    });
    assert_eq!(source, &(path, track), "Run each circuit in a new process");
    Some((reference_files::folder(track.id()), track))
}

#[test]
fn select_only_the_requested_circuit_and_check_its_files() {
    let track = Circuit::Monza;
    let files = [
        track.cache(),
        "drivers.private.json".to_owned(),
        "packages.sha256".to_owned(),
    ]
    .into_iter()
    .map(|name| (format!("{}/{name}", track.id()), vec![1]))
    .collect();
    let pack = reference_files::encode(&files).unwrap();
    let mut index = reference_files::INDEX.to_vec();
    reference_files::append(&mut index, track, &pack).unwrap();
    assert_eq!(select(&index, track).unwrap(), pack);
    assert!(select(&index, Circuit::Spa).is_err());
    reference_files::append(&mut index, Circuit::Spa, &pack).unwrap();
    assert!(select(&index, Circuit::Spa).is_err());
    assert!(select(&index[..index.len() - 1], track).is_err());
}
