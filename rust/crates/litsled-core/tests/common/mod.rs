#![allow(dead_code)]

pub fn deg_to_rad(deg: f32) -> f32 {
    deg * core::f32::consts::PI / 180.0
}

pub fn assert_near(actual: f32, expected: f32, tol: f32, what: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{what}: actual {actual}, expected {expected} +/- {tol}"
    );
}

pub fn quat_norm(f: &litsled_core::madgwick::MadgwickFilter) -> f32 {
    (f.q0 * f.q0 + f.q1 * f.q1 + f.q2 * f.q2 + f.q3 * f.q3).sqrt()
}
