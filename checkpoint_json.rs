//! Save files from the game may be UTF-8 or UTF-16 on Windows.
use serde_json::Value;
use std::io;

pub fn game_json(bytes: &[u8]) -> io::Result<Value> {
    let (little, payload) = if let Some(rest) = bytes.strip_prefix(&[0xff, 0xfe]) {
        (true, rest)
    } else if let Some(rest) = bytes.strip_prefix(&[0xfe, 0xff]) {
        (false, rest)
    } else if bytes.get(1) == Some(&0) {
        (true, bytes)
    } else if bytes.first() == Some(&0) {
        (false, bytes)
    } else {
        return Ok(serde_json::from_slice(
            bytes.strip_prefix(&[0xef, 0xbb, 0xbf]).unwrap_or(bytes),
        )?);
    };
    let (pairs, trailing) = payload.as_chunks::<2>();
    if !trailing.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Truncated UTF-16 checkpoint",
        ));
    }
    let units = pairs
        .iter()
        .copied()
        .map(|p| {
            if little {
                u16::from_le_bytes(p)
            } else {
                u16::from_be_bytes(p)
            }
        })
        .collect::<Vec<_>>();
    Ok(serde_json::from_str(
        &String::from_utf16(&units).map_err(io::Error::other)?,
    )?)
}
