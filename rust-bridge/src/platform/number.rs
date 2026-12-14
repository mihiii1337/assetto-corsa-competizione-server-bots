//! C-locale numeric input used by the original checkpoint reader.
use super::*;

fn prefix(text: &[u8]) -> (usize, bool) {
    let i = text.iter().take_while(|b| b.is_ascii_whitespace()).count();
    (
        i + usize::from(matches!(text.get(i), Some(b'-' | b'+'))),
        text.get(i) == Some(&b'-'),
    )
}
fn decimal(text: &[u8]) -> (f64, usize) {
    let (start, _) = prefix(text);
    let mut end = start;
    while text.get(end).is_some_and(u8::is_ascii_digit) {
        end += 1;
    }
    let mut digits = end - start;
    if text.get(end) == Some(&b'.') {
        end += 1;
        let fraction = end;
        while text.get(end).is_some_and(u8::is_ascii_digit) {
            end += 1;
        }
        digits += end - fraction;
    }
    if digits == 0 {
        return (0., 0);
    }
    if matches!(text.get(end), Some(b'e' | b'E')) {
        let exponent = end;
        end += 1;
        end += usize::from(matches!(text.get(end), Some(b'-' | b'+')));
        let first = end;
        while text.get(end).is_some_and(u8::is_ascii_digit) {
            end += 1;
        }
        if end == first {
            end = exponent;
        }
    }
    let number = std::str::from_utf8(&text[..end])
        .unwrap()
        .trim_start()
        .parse()
        .unwrap();
    (number, end)
}
fn integer(text: &[u8], radix: u32, signed: bool) -> Result<(u32, usize)> {
    if !matches!(radix, 0 | 10 | 16) {
        return Err(INVALID);
    }
    let (mut i, negative) = prefix(text);
    let hex = text.get(i) == Some(&b'0')
        && matches!(text.get(i + 1), Some(b'x' | b'X'))
        && text.get(i + 2).is_some_and(u8::is_ascii_hexdigit);
    let base = match radix {
        0 if hex => 16,
        0 if text.get(i) == Some(&b'0') => 8,
        0 => 10,
        other => other,
    };
    if base == 16 && hex {
        i += 2;
    }
    let start = i;
    let mut value = 0u64;
    while let Some(d) = text.get(i).and_then(|&c| char::from(c).to_digit(base)) {
        value = value
            .saturating_mul(u64::from(base))
            .saturating_add(u64::from(d));
        i += 1;
    }
    if i == start {
        return Ok((0, 0));
    }
    let result = if signed {
        let limit = i32::MAX as u64 + u64::from(negative);
        let magnitude = value.min(limit) as u32;
        if negative {
            magnitude.wrapping_neg()
        } else {
            magnitude
        }
    } else if value > u64::from(u32::MAX) {
        u32::MAX
    } else if negative {
        (value as u32).wrapping_neg()
    } else {
        value as u32
    };
    Ok((result, i))
}
pub(super) fn convert(
    g: &Guest,
    input: u64,
    end_ptr: u64,
    radix: u32,
    signed: Option<bool>,
) -> Result<()> {
    // Read only mapped portions of the string. Adjacent heap pages need not exist.
    let mut token = [0u8; 256];
    let mut used = 0;
    while used < token.len() {
        let addr = input.checked_add(used as u64).ok_or(INVALID)?;
        let n = (token.len() - used).min(4096 - (addr as usize & 4095));
        unsafe {
            check(crate::uc_mem_read(
                g.vm,
                addr,
                token[used..].as_mut_ptr().cast(),
                n,
            ))?;
        }
        if let Some(at) = token[used..used + n].iter().position(|&b| b == 0) {
            used += at;
            break;
        }
        used += n;
    }
    let token = &token[..used];
    let consumed = if let Some(signed) = signed {
        let (v, end) = integer(token, radix, signed)?;
        g.reg(35, &u64::from(v))?;
        end
    } else {
        let (v, end) = decimal(token);
        g.reg(XMM0, &[v.to_bits(), 0])?;
        end
    };
    if consumed == 256 {
        return Err(INVALID);
    }
    if end_ptr != 0 {
        g.write(end_ptr, input.checked_add(consumed as u64).ok_or(INVALID)?)?;
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn checkpoint_numbers_report_the_first_unread_byte() {
        assert_eq!(decimal(b" -2.5e+1,"), (-25., 8));
        assert_eq!(decimal(b".5e-]"), (0.5, 2));
        assert_eq!(decimal(b" -.x"), (0., 0));
        assert_eq!(integer(b"0xff!", 0, false), Ok((255, 4)));
        assert_eq!(integer(b"-2147483650", 10, true), Ok((i32::MIN as u32, 11)));
        assert_eq!(integer(b"-1 ", 10, false), Ok((u32::MAX, 2)));
    }
}
