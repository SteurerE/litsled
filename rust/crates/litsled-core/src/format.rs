//! Fixed-decimal float formatting matching Arduino `Serial.print(value, digits)`
//! on AVR (where `double` is 32-bit float). Avoids `core::fmt` float machinery.

/// Format `value` with `decimals` fractional digits (0..=9) into `buf` and
/// return the formatted string slice.
pub fn format_fixed(value: f32, decimals: u8, buf: &mut [u8]) -> &str {
    let mut pos = 0usize;

    // Helpers to append without panicking on a short buffer.
    macro_rules! push {
        ($b:expr) => {{
            if pos < buf.len() {
                buf[pos] = $b;
                pos += 1;
            }
        }};
    }

    if value.is_nan() {
        push!(b'n');
        push!(b'a');
        push!(b'n');
        return str_from_buf(&buf[..pos]);
    }
    if value.is_infinite() {
        push!(b'i');
        push!(b'n');
        push!(b'f');
        return str_from_buf(&buf[..pos]);
    }
    if value > 4294967040.0 || value < -4294967040.0 {
        push!(b'o');
        push!(b'v');
        push!(b'f');
        return str_from_buf(&buf[..pos]);
    }

    let mut number = value;
    if number < 0.0 {
        push!(b'-');
        number = -number;
    }

    // Match Arduino Print::printFloat rounding: rounding starts at 0.5 and is
    // divided by 10 for each decimal digit.
    let mut rounding: f32 = 0.5;
    for _ in 0..decimals {
        rounding /= 10.0;
    }
    number += rounding;

    let int_part = number as u32;
    let mut remainder = number - (int_part as f32);

    // Integer digits.
    let mut digits = [0u8; 10];
    let mut n = 0usize;
    if int_part == 0 {
        digits[0] = b'0';
        n = 1;
    } else {
        let mut v = int_part;
        while v > 0 && n < digits.len() {
            digits[n] = b'0' + (v % 10) as u8;
            v /= 10;
            n += 1;
        }
    }
    while n > 0 {
        n -= 1;
        push!(digits[n]);
    }

    if decimals > 0 {
        push!(b'.');
    }
    for _ in 0..decimals {
        remainder *= 10.0;
        let to_print = remainder as u32;
        let digit = if to_print > 9 { 9 } else { to_print };
        push!(b'0' + digit as u8);
        remainder -= to_print as f32;
    }

    str_from_buf(&buf[..pos])
}

fn str_from_buf(bytes: &[u8]) -> &str {
    // Safety: format_fixed only writes ASCII digits, sign, dot and the
    // lowercase tokens "nan"/"inf"/"ovf".
    unsafe { core::str::from_utf8_unchecked(bytes) }
}
