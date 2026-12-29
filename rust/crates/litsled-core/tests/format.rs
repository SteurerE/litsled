use litsled_core::format::format_fixed;

fn fmt(value: f32, decimals: u8) -> String {
    let mut buf = [0u8; 32];
    format_fixed(value, decimals, &mut buf).to_string()
}

#[test]
fn formats_with_arduino_like_rounding() {
    assert_eq!(fmt(0.0, 1), "0.0");
    assert_eq!(fmt(0.0, 2), "0.00");
    assert_eq!(fmt(12.345, 1), "12.3");
    assert_eq!(fmt(1.25, 2), "1.25");
    assert_eq!(fmt(-2.5, 2), "-2.50");
    assert_eq!(fmt(123.456, 2), "123.46");
    assert_eq!(fmt(20.0, 1), "20.0");
    assert_eq!(fmt(-0.5, 2), "-0.50");
}

#[test]
fn short_buffer_does_not_panic() {
    let mut buf = [0u8; 3];
    let s = format_fixed(123.456, 2, &mut buf);
    assert_eq!(s, "123");
}
