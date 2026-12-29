use litsled_core::math::{asinf, atan2f, copysignf, fabsf, sqrtf};

#[test]
fn sqrt_matches_std() {
    for &x in &[
        1e-6f32, 0.0001, 0.01, 0.25, 0.5, 0.999, 1.0, 2.0, 3.0, 9.81, 100.0, 16384.0, 1e6,
    ] {
        let expected = x.sqrt();
        let actual = sqrtf(x);
        assert!(
            (actual - expected).abs() <= expected * 1e-5,
            "sqrtf({x}) = {actual}, expected {expected}"
        );
    }
    assert_eq!(sqrtf(0.0), 0.0);
    assert_eq!(sqrtf(-1.0), 0.0);
}

#[test]
fn atan2_matches_std_across_quadrants() {
    let values = [
        (0.0f32, 1.0f32),
        (1.0, 1.0),
        (-1.0, 1.0),
        (1.0, -1.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.5, 0.866),
        (-3.0, 2.0),
        (1e-4, -5.0),
    ];
    for &(y, x) in &values {
        let expected = y.atan2(x);
        let actual = atan2f(y, x);
        assert!(
            (actual - expected).abs() <= 2e-4,
            "atan2f({y}, {x}) = {actual}, expected {expected}"
        );
    }
    assert_eq!(atan2f(0.0, 0.0), 0.0);
}

#[test]
fn asin_matches_std() {
    for i in -99..=99 {
        let x = i as f32 / 100.0;
        let expected = x.asin();
        let actual = asinf(x);
        assert!(
            (actual - expected).abs() <= 2e-4,
            "asinf({x}) = {actual}, expected {expected}"
        );
    }
    assert!((asinf(1.0) - core::f32::consts::FRAC_PI_2).abs() <= 1e-6);
    assert!((asinf(-1.0) + core::f32::consts::FRAC_PI_2).abs() <= 1e-6);
}

#[test]
fn fabs_and_copysign() {
    assert_eq!(fabsf(-2.5), 2.5);
    assert_eq!(fabsf(2.5), 2.5);
    assert_eq!(copysignf(1.0, -2.0), -1.0);
    assert_eq!(copysignf(-1.0, 2.0), 1.0);
}
