//! Shared by the local pack compiler, launcher worker and driver.
//! One worker runs one session. Its read-only inputs live until that process exits.
use flate2::{read::ZlibDecoder, write::ZlibEncoder, Compression};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    fs,
    io::{self, Cursor, Read, Write},
    path::{Path, PathBuf},
    sync::OnceLock,
};

#[path = "rust-bridge/src/track/circuit.rs"]
pub mod circuit;
use circuit::Circuit;

const MAGIC: &[u8] = b"SBRF\x01\0\0\0";
pub(crate) const MAX: usize = 128 * 1024 * 1024;
pub(crate) const MAX_FILE: usize = 64 * 1024 * 1024;
const ROOT: &str = "::game-references::";
type Files = BTreeMap<PathBuf, Vec<u8>>;
static FILES: OnceLock<Files> = OnceLock::new();

fn invalid() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        "Invalid Game Engine reference pack.",
    )
}

fn key(name: &str) -> io::Result<PathBuf> {
    if name.len() > 240
        || name.split('/').next().and_then(Circuit::from_id).is_none()
        || !name.contains('/')
        || name.split('/').any(|s| {
            s.is_empty()
                || s.ends_with('.')
                || !s
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b))
        })
    {
        return Err(invalid());
    }
    Ok(Path::new(ROOT).join(name))
}

pub fn encode(files: &BTreeMap<String, Vec<u8>>) -> io::Result<Vec<u8>> {
    if files.is_empty() || files.len() > 128 {
        return Err(invalid());
    }
    let mut raw = Vec::new();
    for (name, data) in files {
        key(name)?;
        if data.is_empty() || data.len() > MAX_FILE || raw.len() + 5 + name.len() + data.len() > MAX
        {
            return Err(invalid());
        }
        raw.push(name.len() as u8);
        raw.extend(name.as_bytes());
        raw.extend((data.len() as u32).to_le_bytes());
        raw.extend(data);
    }
    let mut header = MAGIC.to_vec();
    header.extend(Sha256::digest(&raw));
    let mut encoder = ZlibEncoder::new(header, Compression::fast());
    encoder.write_all(&raw)?;
    let pack = encoder.finish()?;
    if pack.len() > MAX {
        return Err(invalid());
    }
    Ok(pack)
}

fn take<'a>(bytes: &mut &'a [u8], count: usize) -> io::Result<&'a [u8]> {
    let (value, rest) = bytes.split_at_checked(count).ok_or_else(invalid)?;
    *bytes = rest;
    Ok(value)
}

fn decode(mut pack: &[u8]) -> io::Result<Files> {
    if pack.len() > MAX || take(&mut pack, MAGIC.len())? != MAGIC {
        return Err(invalid());
    }
    let hash = take(&mut pack, 32)?;
    let mut raw = Vec::new();
    let mut decoder = ZlibDecoder::new(pack);
    decoder
        .by_ref()
        .take(MAX as u64 + 1)
        .read_to_end(&mut raw)?;
    if raw.is_empty()
        || raw.len() > MAX
        || decoder.total_in() != pack.len() as u64
        || &Sha256::digest(&raw)[..] != hash
    {
        return Err(invalid());
    }
    let mut bytes = raw.as_slice();
    let mut files = Files::new();
    while !bytes.is_empty() {
        let n = take(&mut bytes, 1)?[0] as usize;
        let name = std::str::from_utf8(take(&mut bytes, n)?).map_err(|_| invalid())?;
        let len = u32::from_le_bytes(take(&mut bytes, 4)?.try_into().unwrap()) as usize;
        if !(1..=MAX_FILE).contains(&len)
            || files.len() >= 128
            || files
                .insert(key(name)?, take(&mut bytes, len)?.to_vec())
                .is_some()
        {
            return Err(invalid());
        }
    }
    Ok(files)
}

// A session needs one circuit. Store each compressed profile separately so that
// the worker and the driver do not expand or pass the other 24 profiles.
pub const INDEX: &[u8; 8] = b"SBRI\x01\0\0\0";

pub fn append(out: &mut Vec<u8>, track: Circuit, pack: &[u8]) -> io::Result<()> {
    if !pack.starts_with(MAGIC) || pack.len() > MAX {
        return Err(invalid());
    }
    out.extend(Sha256::digest(track.id().as_bytes()));
    out.extend((pack.len() as u32).to_le_bytes());
    out.extend(pack);
    Ok(())
}

pub fn index(data: &[u8]) -> io::Result<BTreeMap<Circuit, &[u8]>> {
    let mut rest = data.strip_prefix(INDEX).ok_or_else(invalid)?;
    let mut entries = BTreeMap::new();
    let keys: BTreeMap<_, _> = Circuit::ALL
        .into_iter()
        .map(|c| (<[u8; 32]>::from(Sha256::digest(c.id().as_bytes())), c))
        .collect();
    while !rest.is_empty() {
        let id = *keys.get(take(&mut rest, 32)?).ok_or_else(invalid)?;
        let len = u32::from_le_bytes(take(&mut rest, 4)?.try_into().unwrap()) as usize;
        let pack = take(&mut rest, len)?;
        if len > MAX || !pack.starts_with(MAGIC) || entries.insert(id, pack).is_some() {
            return Err(invalid());
        }
    }
    if entries.is_empty() {
        return Err(invalid());
    }
    Ok(entries)
}

pub fn check_entry(track: Circuit, pack: &[u8]) -> io::Result<()> {
    let data = decode(pack)?;
    let dir = folder(track.id());
    if !data.keys().all(|p| p.starts_with(&dir))
        || !data.contains_key(&dir.join(track.cache()))
        || !data.contains_key(&dir.join("drivers.private.json"))
        || !data.contains_key(&dir.join("packages.sha256"))
    {
        return Err(invalid());
    }
    Ok(())
}

pub fn mount(pack: &[u8]) -> io::Result<()> {
    FILES.set(decode(pack)?).map_err(|_| invalid())
}
pub fn folder(id: &str) -> PathBuf {
    Path::new(ROOT).join(id)
}
pub fn embedded(path: &Path) -> bool {
    path.starts_with(ROOT)
}

// Frame only the binary part. The normal JSON settings follow it.
pub fn send(mut output: impl Write, pack: &[u8]) -> io::Result<()> {
    if pack.len() > MAX {
        return Err(invalid());
    }
    output.write_all(&[0xf1])?;
    output.write_all(&(pack.len() as u32).to_le_bytes())?;
    output.write_all(pack)
}
pub fn receive(mut input: impl Read) -> io::Result<()> {
    let mut size = [0; 4];
    input.read_exact(&mut size)?;
    let n = u32::from_le_bytes(size) as usize;
    if n > MAX {
        return Err(invalid());
    }
    let mut pack = vec![0; n];
    input.read_exact(&mut pack)?;
    mount(&pack)
}

fn files() -> io::Result<&'static Files> {
    FILES.get().ok_or_else(invalid)
}
fn lookup(path: &Path) -> io::Result<&'static [u8]> {
    files()?.get(path).map(Vec::as_slice).ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::NotFound,
            "Missing embedded Game Engine data.",
        )
    })
}
pub fn open(path: impl AsRef<Path>) -> io::Result<Box<dyn Read>> {
    let p = path.as_ref();
    if embedded(p) {
        Ok(Box::new(Cursor::new(lookup(p)?)))
    } else {
        Ok(Box::new(fs::File::open(p)?))
    }
}
pub fn read(path: impl AsRef<Path>) -> io::Result<Vec<u8>> {
    let p = path.as_ref();
    if embedded(p) {
        Ok(lookup(p)?.to_vec())
    } else {
        fs::read(p)
    }
}
pub fn is_file(path: impl AsRef<Path>) -> bool {
    let p = path.as_ref();
    if embedded(p) {
        lookup(p).is_ok()
    } else {
        p.is_file()
    }
}
pub fn is_dir(path: impl AsRef<Path>) -> bool {
    let p = path.as_ref();
    if embedded(p) {
        files().is_ok_and(|f| f.keys().any(|k| k != p && k.starts_with(p)))
    } else {
        p.is_dir()
    }
}
pub fn list(path: impl AsRef<Path>) -> io::Result<Vec<PathBuf>> {
    let p = path.as_ref();
    if !embedded(p) {
        return fs::read_dir(p)?.map(|e| e.map(|e| e.path())).collect();
    }
    let mut entries: Vec<_> = files()?
        .keys()
        .filter_map(|f| f.strip_prefix(p).ok()?.iter().next().map(|n| p.join(n)))
        .collect();
    entries.sort();
    entries.dedup();
    if entries.is_empty() {
        return Err(invalid());
    }
    Ok(entries)
}

// The install directory and file times can change when a game moves.
// Check the complete package contents before accepting different timestamps.
pub fn package_hashes(dir: &Path) -> io::Result<Vec<u8>> {
    let mut hashes = BTreeMap::new();
    let mut buffer = vec![0u8; 1024 * 1024];
    for entry in fs::read_dir(dir)? {
        let path = entry?.path();
        if !path
            .extension()
            .is_some_and(|n| n.eq_ignore_ascii_case("pak"))
        {
            continue;
        }
        let name = path
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or_else(invalid)?
            .to_owned();
        let mut hash = Sha256::new();
        let mut file = fs::File::open(&path)?;
        loop {
            let n = file.read(&mut buffer)?;
            if n == 0 {
                break;
            }
            hash.update(&buffer[..n]);
        }
        hashes.insert(name, format!("{:x}", hash.finalize()));
    }
    if hashes.is_empty() {
        return Err(invalid());
    }
    Ok(serde_json::to_vec(&hashes)?)
}

pub fn package_match(dir: &Path, track: &str) -> io::Result<bool> {
    let expected = lookup(&folder(track).join("packages.sha256"))?;
    Ok(package_hashes(dir)? == expected)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn round_trip_without_extraction_and_keep_driver_settings() {
        let files = BTreeMap::from([("misano/checkpoint/1P.json".to_owned(), vec![42, 0, 2])]);
        let payload = encode(&files).unwrap();
        let mut stream = Vec::new();
        send(&mut stream, &payload).unwrap();
        assert_eq!(stream[0], 0xf1);
        stream.extend(b"{}");
        let mut cursor = &stream[1..];
        receive(&mut cursor).unwrap();
        assert_eq!(cursor, b"{}");
        let dir = folder("misano").join("checkpoint");
        let path = dir.join("1P.json");
        assert!(is_dir(&dir) && is_file(&path));
        assert_eq!(list(&dir).unwrap().as_slice(), std::slice::from_ref(&path));
        assert_eq!(read(&path).unwrap(), [42, 0, 2]);
        assert!(open(dir.join("missing")).is_err());
        assert!(!dir.exists());
    }
    #[test]
    fn compare_package_contents_across_installation_folders() {
        let dir = std::env::current_exe()
            .unwrap()
            .parent()
            .unwrap()
            .join(format!("test-packages-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let moved = dir.join("moved");
        fs::create_dir(&moved).unwrap();
        let name = "test.pak";
        fs::write(dir.join(name), b"example1").unwrap();
        fs::write(moved.join(name), b"example1").unwrap();
        assert_eq!(
            package_hashes(&dir).unwrap(),
            package_hashes(&moved).unwrap()
        );
        fs::write(moved.join(name), b"example2").unwrap();
        assert_ne!(
            package_hashes(&dir).unwrap(),
            package_hashes(&moved).unwrap()
        );
        fs::remove_file(moved.join(name)).unwrap();
        fs::remove_file(dir.join(name)).unwrap();
        fs::remove_dir(moved).unwrap();
        fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn independent_circuits_round_trip_and_detect_mismatched_entries() {
        let mut bundle = INDEX.to_vec();
        for t in Circuit::ALL {
            let id = t.id();
            let files = [
                t.cache(),
                "drivers.private.json".into(),
                "packages.sha256".into(),
            ]
            .map(|key| (format!("{id}/{key}"), id.as_bytes().to_vec()));
            append(&mut bundle, t, &encode(&files.into()).unwrap()).unwrap();
        }
        let entries = index(&bundle).unwrap();
        assert_eq!(entries.len(), 25);
        for (t, pack) in &entries {
            check_entry(*t, pack).unwrap();
        }
        assert!(check_entry(Circuit::Nurburgring, entries[&Circuit::Nurburgring24h]).is_err());
        assert!(index(&bundle[..bundle.len() - 1]).is_err());
        let mut duplicate = bundle.clone();
        append(&mut duplicate, Circuit::Spa, entries[&Circuit::Spa]).unwrap();
        assert!(index(&duplicate).is_err());
        duplicate[INDEX.len()] ^= 1;
        assert!(index(&duplicate).is_err());
    }
    #[test]
    fn invalid_names_and_corrupt_packs_fail() {
        for name in [
            "misano/../a",
            "misano/",
            "misano/./a",
            "misano/a:b",
            "C:/other",
            "/other",
            r"misano/a\b",
        ] {
            assert!(key(name).is_err());
        }
        let mut pack = encode(&BTreeMap::from([("misano/test".into(), vec![1, 2, 3])])).unwrap();
        assert!(decode(&pack[..26]).is_err());
        pack[8] ^= 1;
        assert!(decode(&pack).is_err());
        assert!(receive(&[255; 4][..]).is_err());
    }
}
