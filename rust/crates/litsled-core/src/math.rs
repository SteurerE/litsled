//! Single-precision float math with a small footprint for AVR.
//!
//! `sqrtf`, `atan2f` and `asinf` are implemented locally (small polynomials /
//! Newton iterations) to avoid pulling in the large `compiler-builtins` math
//! implementations (which internally use f64). `sinf`/`cosf` bind to the
//! platform libm and are only used by `gravity_from_angles` in host tests; the
//! firmware derives gravity directly from the quaternion.

pub fn sqrtf(x: f32) -> f32 {
    if !(x > 0.0) {
        return 0.0;
    }
    // Bit-level initial estimate, then three Newton iterations.
    let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1fc0_0000);
    y = 0.5 * (y + x / y);
    y = 0.5 * (y + x / y);
    y = 0.5 * (y + x / y);
    y
}

pub fn fabsf(x: f32) -> f32 {
    f32::from_bits(x.to_bits() & 0x7fff_ffff)
}

pub fn copysignf(x: f32, y: f32) -> f32 {
    f32::from_bits((x.to_bits() & 0x7fff_ffff) | (y.to_bits() & 0x8000_0000))
}

/// atan(x) for 0 <= x <= 1, minimax-style polynomial (max error ~1e-5 rad).
fn atan_unit(x: f32) -> f32 {
    let x2 = x * x;
    let mut poly = 0.020_835_1f32;
    poly = poly * x2 - 0.085_133_0;
    poly = poly * x2 + 0.180_141_0;
    poly = poly * x2 - 0.330_299_5;
    poly = poly * x2 + 0.999_866_0;
    x * poly
}

const PI: f32 = 3.141_592_65;

pub fn atan2f(y: f32, x: f32) -> f32 {
    if x == 0.0 && y == 0.0 {
        return 0.0;
    }
    let ax = fabsf(x);
    let ay = fabsf(y);
    let (z, swapped) = if ay > ax {
        (ax / ay, true)
    } else {
        (ay / ax, false)
    };
    let a = atan_unit(z);
    let mut angle = if swapped { PI / 2.0 - a } else { a };
    if x < 0.0 {
        angle = PI - angle;
    }
    if y < 0.0 {
        angle = -angle;
    }
    angle
}

pub fn asinf(x: f32) -> f32 {
    if x >= 1.0 {
        return PI / 2.0;
    }
    if x <= -1.0 {
        return -PI / 2.0;
    }
    let radicand = 1.0 - x * x;
    if radicand <= 0.0 {
        return if x > 0.0 { PI / 2.0 } else { -PI / 2.0 };
    }
    atan2f(x, sqrtf(radicand))
}

pub fn sinf(x: f32) -> f32 {
    unsafe { c_sinf(x) }
}

pub fn cosf(x: f32) -> f32 {
    unsafe { c_cosf(x) }
}

extern "C" {
    #[link_name = "sinf"]
    fn c_sinf(x: f32) -> f32;
    #[link_name = "cosf"]
    fn c_cosf(x: f32) -> f32;
}
