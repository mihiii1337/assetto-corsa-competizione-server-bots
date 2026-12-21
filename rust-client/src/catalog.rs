//! The pack contains only compressed numeric layouts. The build defaults to an empty pack.
use flate2::read::ZlibDecoder;
use misano_bridge::independent;
use sha2::{Digest, Sha256};
use std::io::{self, Read};

pub const MAGIC: &[u8; 8] = b"SBRD\x01\0\0\0";
const DATA: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/layouts.bin"));
pub const LIMIT: usize = 2 * 1024 * 1024;

fn invalid() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        "Invalid circuit package. Extract the original ZIP again.",
    )
}

// Slots are keyed by a digest of the server track ID, not by display order.
// The payload digest also covers the key. This detects damage, not authorship.
fn find<'a>(pack: &'a [u8], id: &str) -> io::Result<Option<(&'a [u8], &'a [u8])>> {
    if pack.is_empty() {
        return Ok(None);
    }
    let mut rest = pack.strip_prefix(MAGIC).ok_or_else(invalid)?;
    let key = Sha256::digest(id.as_bytes());
    let mut found = None;
    let mut entries = 0;
    while !rest.is_empty() {
        let (entry, tail) = rest.split_at_checked(68).ok_or_else(invalid)?;
        let n = u32::from_le_bytes(entry[32..36].try_into().unwrap()) as usize;
        entries += 1;
        if n == 0 || n > LIMIT || entries > independent::circuit_files().len() {
            return Err(invalid());
        }
        let (payload, next) = tail.split_at_checked(n).ok_or_else(invalid)?;
        if entry[..32] == key[..] && found.replace((payload, &entry[36..])).is_some() {
            return Err(invalid());
        }
        rest = next;
    }
    if entries != independent::circuit_files().len() {
        return Err(invalid());
    }
    Ok(found)
}

fn decode(pack: &[u8], id: &str) -> io::Result<Vec<u8>> {
    let (payload, expected) = find(pack, id)?.ok_or_else(invalid)?;
    let digest = Sha256::new()
        .chain_update(Sha256::digest(id.as_bytes()))
        .chain_update(payload)
        .finalize();
    if &digest[..] != expected {
        return Err(invalid());
    }
    let mut raw = Vec::new();
    let mut reader = ZlibDecoder::new(payload);
    reader
        .by_ref()
        .take(LIMIT as u64 + 1)
        .read_to_end(&mut raw)?;
    if raw.is_empty() || raw.len() > LIMIT || reader.total_in() != payload.len() as u64 {
        return Err(invalid());
    }
    Ok(raw)
}

pub fn included() -> bool {
    !DATA.is_empty()
}
pub fn layout(id: &str) -> io::Result<Vec<u8>> {
    decode(DATA, id)
}
pub fn check() -> io::Result<()> {
    if included() {
        for &(id, _) in independent::circuit_files() {
            independent::validate_layout(id, &layout(id)?)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_a_truncated_pack_without_reading_a_file() {
        for n in 0..69 {
            let mut bytes = MAGIC.to_vec();
            bytes.extend(vec![0; n]);
            assert!(find(&bytes, "misano").is_err());
        }
        assert!(find(&[], "misano").unwrap().is_none());
    }
    #[test]
    fn verify_every_embedded_layout() {
        check().unwrap();
        if included() {
            let mut damaged = DATA.to_vec();
            let last = independent::circuit_files().last().unwrap().0;
            *damaged.last_mut().unwrap() ^= 1;
            assert!(decode(&damaged, last).is_err());
            assert!(layout("../bad").is_err());
        }
    }
}
