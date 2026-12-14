//! The solver writes diagnostics to two private streams. Format each copied
//! scalar separately; guest pointers and guest format strings never reach stdio.
use super::*;
use std::{collections::VecDeque, ffi::CString};

const FIRST: u64 = 0x22018200;
const MAX_TEXT: usize = 4096;
const MAX_LINE: usize = 512;
pub(super) fn stream(index: u64) -> Result<u64> {
    match index {
        1 => Ok(FIRST),
        2 => Ok(FIRST + 128),
        _ => Err(INVALID),
    }
}
fn index(token: u64) -> Result<usize> {
    if token == FIRST {
        Ok(0)
    } else if token == FIRST + 128 {
        Ok(1)
    } else {
        Err(INVALID)
    }
}
fn string(g: &Guest, mut ptr: u64) -> Result<Vec<u8>> {
    let mut result = Vec::new();
    let mut chunk = [0u8; 256];
    while result.len() < MAX_TEXT {
        let n = chunk
            .len()
            .min(4096 - (ptr as usize & 4095))
            .min(MAX_TEXT - result.len());
        unsafe {
            check(crate::uc_mem_read(g.vm, ptr, chunk.as_mut_ptr().cast(), n))?;
        }
        if let Some(end) = chunk[..n].iter().position(|&b| b == 0) {
            result.extend_from_slice(&chunk[..end]);
            return Ok(result);
        }
        result.extend_from_slice(&chunk[..n]);
        ptr = ptr.checked_add(n as u64).ok_or(INVALID)?;
    }
    Err(INVALID)
}
#[link(name = "msvcrt", kind = "raw-dylib")]
extern "C" {
    fn _snprintf(buf: *mut i8, n: usize, format: *const i8, ...) -> i32;
}
fn scalar(g: &Guest, fmt: &[u8], mut p: usize, arg: u64, out: &mut Vec<u8>) -> Result<usize> {
    let start = p;
    p += 1;
    while fmt.get(p).is_some_and(|c| b"-+ 0#".contains(c)) {
        p += 1;
    }
    let width = p;
    while fmt.get(p).is_some_and(u8::is_ascii_digit) {
        p += 1;
    }
    if p - width > 3 {
        return Err(INVALID);
    }
    if fmt.get(p) == Some(&b'.') {
        p += 1;
        let digits = p;
        while fmt.get(p).is_some_and(u8::is_ascii_digit) {
            p += 1;
        }
        if !(1..=3).contains(&(p - digits)) {
            return Err(INVALID);
        }
    }
    let mut spec = fmt[start..p].to_vec();
    let suffix = [b"I64".as_slice(), b"ll", b"l", b"h", b"z"]
        .into_iter()
        .find(|s| fmt[p..].starts_with(s))
        .unwrap_or_default();
    p += suffix.len();
    let kind = *fmt.get(p).ok_or(INVALID)?;
    let wide = matches!(suffix, b"ll" | b"I64" | b"z");
    if wide && b"diuoxX".contains(&kind) {
        spec.extend_from_slice(b"ll");
    }
    spec.push(kind);
    let spec = CString::new(spec).map_err(|_| INVALID)?;
    let mut buffer = [0i8; MAX_TEXT + 1];
    let (buf, len, f) = (buffer.as_mut_ptr(), buffer.len(), spec.as_ptr());
    let n = unsafe {
        match kind {
            b'd' | b'i' if wide => _snprintf(buf, len, f, arg as i64),
            b'u' | b'o' | b'x' | b'X' if wide => _snprintf(buf, len, f, arg),
            b'd' | b'i' => _snprintf(
                buf,
                len,
                f,
                if suffix == b"h" {
                    arg as i16 as i32
                } else {
                    arg as i32
                },
            ),
            b'u' | b'o' | b'x' | b'X' => _snprintf(
                buf,
                len,
                f,
                if suffix == b"h" {
                    arg as u16 as u32
                } else {
                    arg as u32
                },
            ),
            b'f' | b'F' | b'e' | b'E' | b'g' | b'G' if suffix.is_empty() || suffix == b"l" => {
                _snprintf(buf, len, f, f64::from_bits(arg))
            }
            b'c' if suffix.is_empty() => _snprintf(buf, len, f, arg as u8 as i32),
            b's' if suffix.is_empty() => {
                let text = CString::new(string(g, arg)?).map_err(|_| INVALID)?;
                _snprintf(buf, len, f, text.as_ptr())
            }
            _ => return Err(INVALID),
        }
    };
    let bytes = usize::try_from(n).map_err(|_| INVALID)?;
    if bytes > MAX_TEXT - out.len() {
        return Err(INVALID);
    }
    out.extend(buffer[..bytes].iter().map(|b| *b as u8));
    Ok(p + 1)
}
#[derive(Default)]
pub(super) struct Streams {
    pending: [Vec<u8>; 2],
    overflow: [bool; 2],
    recent: VecDeque<String>,
    count: u64,
}
impl Streams {
    fn finish(&mut self, idx: usize) {
        if self.pending[idx].is_empty() {
            return;
        }
        let mut text = String::from_utf8_lossy(&self.pending[idx])
            .trim_end_matches('\r')
            .to_owned();
        if self.overflow[idx] {
            text.push_str(" [...]");
        }
        self.pending[idx].clear();
        self.overflow[idx] = false;
        self.count = self.count.saturating_add(1);
        if self.count <= 8 || self.count.is_power_of_two() {
            eprintln!(
                "Physics guest {} #{}: {}",
                ["stdout", "stderr"][idx],
                self.count,
                text
            );
        }
        if self.recent.len() == 32 {
            self.recent.pop_front();
        }
        self.recent.push_back(text);
    }
    pub(super) fn flush(&mut self, token: u64) -> Result<()> {
        if token == 0 {
            self.finish(0);
            self.finish(1);
        } else {
            self.finish(index(token)?);
        }
        Ok(())
    }
    pub(super) fn print(&mut self, g: &Guest, handle: u64, fmt: u64, mut args: u64) -> Result<u64> {
        let idx = index(handle)?;
        let fmt = string(g, fmt)?;
        let mut out = Vec::new();
        let mut i = 0;
        while i < fmt.len() {
            if fmt[i] == b'%' && fmt.get(i + 1) != Some(&b'%') {
                i = scalar(g, &fmt, i, g.read(args)?, &mut out)?;
                args = args.checked_add(8).ok_or(INVALID)?;
            } else {
                if out.len() == MAX_TEXT {
                    return Err(INVALID);
                }
                out.push(fmt[i]);
                i += if fmt[i] == b'%' { 2 } else { 1 };
            }
        }
        for &c in &out {
            if c == b'\n' {
                self.finish(idx);
            } else if self.pending[idx].len() < MAX_LINE {
                self.pending[idx].push(c);
            } else {
                self.overflow[idx] = true;
            }
        }
        Ok(out.len() as u64)
    }
}
