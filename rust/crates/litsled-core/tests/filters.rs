mod common;
use common::{assert_near, deg_to_rad};
use litsled_core::estimator::{
    gravity_from_angles, scale_raw_motion, AttitudeSample, ImuSample, StateEstimator, ACCEL_LSB_PER_G,
    G,
};
use litsled_core::filters::{EmaFilter, MedianFilter};

// ============== Median filter ==============

#[test]
fn median_startup_uses_zero_initialized_buffer() {
    let mut f = MedianFilter::new();
    assert_near(f.update(1.0), 0.0, 0.0, "1");
    assert_near(f.update(2.0), 0.0, 0.0, "2");
    assert_near(f.update(3.0), 1.0, 0.0, "3");
    assert_near(f.update(4.0), 2.0, 0.0, "4");
    assert_near(f.update(5.0), 3.0, 0.0, "5");
}

#[test]
fn median_rejects_spikes_and_preserves_step_edges() {
    let mut f = MedianFilter::new();
    assert_near(f.update(1.0), 0.0, 0.0, "1");
    assert_near(f.update(1.0), 0.0, 0.0, "2");
    assert_near(f.update(1.0), 1.0, 0.0, "3");
    assert_near(f.update(1.0), 1.0, 0.0, "4");
    assert_near(f.update(1.0), 1.0, 0.0, "5");

    assert_near(f.update(100.0), 1.0, 0.0, "positive spike");
    assert_near(f.update(1.0), 1.0, 0.0, "after spike 1");
    assert_near(f.update(1.0), 1.0, 0.0, "after spike 2");
    assert_near(f.update(-100.0), 1.0, 0.0, "negative spike");

    let mut s = MedianFilter::new();
    assert_near(s.update(-2.0), 0.0, 0.0, "s1");
    assert_near(s.update(-2.0), 0.0, 0.0, "s2");
    assert_near(s.update(-2.0), -2.0, 0.0, "s3");
    assert_near(s.update(-2.0), -2.0, 0.0, "s4");
    assert_near(s.update(-2.0), -2.0, 0.0, "s5");
    assert_near(s.update(5.0), -2.0, 0.0, "step 1");
    assert_near(s.update(5.0), -2.0, 0.0, "step 2");
    assert_near(s.update(5.0), 5.0, 0.0, "step 3");
    assert_near(s.update(5.0), 5.0, 0.0, "step 4");
    assert_near(s.update(5.0), 5.0, 0.0, "step 5");
}

#[test]
fn median_orders_negative_values_and_reset() {
    let mut f = MedianFilter::new();
    for v in [-3.0f32, -1.0, -2.0, -5.0, -4.0] {
        f.update(v);
    }
    assert_near(f.update(-3.0), -3.0, 0.0, "median");

    f.reset();
    assert_near(f.update(7.0), 0.0, 0.0, "reset");
}

// ============== EMA filter ==============

#[test]
fn ema_initializes_to_first_sample() {
    let mut f = EmaFilter::new(0.15);
    assert!(!f.initialized);
    assert_near(f.update(2.0), 2.0, 0.0, "first");
    assert!(f.initialized);
    assert_near(f.update(4.0), 2.3, 1e-6, "second");
    assert_near(f.update(4.0), 2.555, 1e-5, "third");
}

#[test]
fn ema_step_response_and_reset() {
    let mut f = EmaFilter::new(0.15);
    f.update(0.0);
    let mut value = 0.0f32;
    for _ in 0..10 {
        value = f.update(1.0);
        assert!((0.0..=1.0).contains(&value));
    }
    assert_near(value, 0.8031259, 1e-5, "step response");

    f.reset();
    assert!(!f.initialized);
    assert_near(f.update(3.0), 3.0, 0.0, "reset");
}

// ============== State estimator ==============

#[test]
fn scales_raw_counts_with_bias() {
    let raw = ImuSample {
        ax: 16384,
        ay: -8192,
        az: 16384,
        gx: 262,
        gy: -131,
        gz: 0,
    };
    let s = scale_raw_motion(&raw, 1.0, 0.0, 0.5);
    assert_near(s.ax_g, 1.0, 0.0, "ax_g");
    assert_near(s.ay_g, -0.5, 0.0, "ay_g");
    assert_near(s.az_g, 1.0, 0.0, "az_g");
    assert_near(s.gx_dps, 1.0, 1e-5, "gx_dps");
    assert_near(s.gy_dps, -1.0, 1e-5, "gy_dps");
    assert_near(s.gz_dps, -0.5, 1e-5, "gz_dps");
}

#[test]
fn gravity_from_angles_matches_expected() {
    let (gx, gy, gz) = gravity_from_angles(20.0, 0.0);
    assert_near(gx, -deg_to_rad(20.0).sin() * G, 1e-4, "gx");
    assert_near(gy, 0.0, 1e-4, "gy");
    assert_near(gz, deg_to_rad(20.0).cos() * G, 1e-4, "gz");

    let (gx, gy, gz) = gravity_from_angles(0.0, -30.0);
    assert_near(gx, 0.0, 1e-4, "gx2");
    assert_near(gy, deg_to_rad(-30.0).sin() * G, 1e-4, "gy2");
    assert_near(gz, deg_to_rad(-30.0).cos() * G, 1e-4, "gz2");
}

#[test]
fn stationary_flat_removes_gravity() {
    let mut est = StateEstimator::new();
    est.begin(500.0);
    let mut out = AttitudeSample::default();
    for _ in 0..200 {
        est.set_delta_time(0.002);
        out = est.update(&ImuSample {
            az: 16384,
            ..Default::default()
        });
    }
    assert_near(est.pitch(), 0.0, 0.1, "pitch");
    assert_near(est.roll(), 0.0, 0.1, "roll");
    assert_near(out.gravity_x, 0.0, 0.01, "gravity_x");
    assert_near(out.gravity_z, 9.81, 1e-3, "gravity_z");
    assert_near(out.accel_x, 0.0, 0.01, "accel_x");
    assert_near(out.accel_y, 0.0, 0.01, "accel_y");
    assert_near(out.accel_z, 0.0, 0.01, "accel_z");
}

#[test]
fn stationary_pitch_removes_gravity() {
    let mut est = StateEstimator::new();
    est.begin(500.0);
    let pitch_deg = 20.0f32;
    let ax = (-deg_to_rad(pitch_deg).sin() * ACCEL_LSB_PER_G).round() as i16;
    let az = (deg_to_rad(pitch_deg).cos() * ACCEL_LSB_PER_G).round() as i16;

    let mut out = AttitudeSample::default();
    for _ in 0..2500 {
        est.set_delta_time(0.002);
        out = est.update(&ImuSample {
            ax,
            az,
            ..Default::default()
        });
    }
    // The filter has a slow ~0.2 deg oscillation around the true angle (large
    // fixed beta of 1.0); it settles to within a quarter degree.
    assert_near(est.pitch(), pitch_deg, 0.25, "pitch");
    assert_near(est.roll(), 0.0, 0.1, "roll");
    assert_near(
        out.gravity_x,
        -deg_to_rad(pitch_deg).sin() * 9.81,
        0.05,
        "gravity_x",
    );
    assert_near(
        out.gravity_z,
        deg_to_rad(pitch_deg).cos() * 9.81,
        0.02,
        "gravity_z",
    );
    assert_near(out.accel_x, 0.0, 0.06, "accel_x");
    assert_near(out.accel_z, 0.0, 0.02, "accel_z");
}

#[test]
fn applies_gyro_bias() {
    let mut est = StateEstimator::new();
    est.begin(500.0);
    est.gyro_bias_x = 2.0;
    est.gyro_bias_y = -1.0;
    est.gyro_bias_z = 0.0;

    let gx = 262i16;
    let gy = -131i16;
    let gz = 0i16;

    for _ in 0..2500 {
        est.set_delta_time(0.002);
        est.update(&ImuSample {
            az: 16384,
            gx,
            gy,
            gz,
            ..Default::default()
        });
    }
    assert_near(est.pitch(), 0.0, 0.05, "pitch");
    assert_near(est.roll(), 0.0, 0.05, "roll");

    let mut drift = StateEstimator::new();
    drift.begin(500.0);
    let gx10 = (10.0f32 * 131.0).round() as i16;
    for _ in 0..250 {
        drift.set_delta_time(0.002);
        drift.update(&ImuSample {
            gx: gx10,
            ..Default::default()
        });
    }
    assert_near(drift.roll(), 5.0, 0.1, "roll drift");
}
