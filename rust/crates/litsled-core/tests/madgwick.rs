mod common;
use common::{assert_near, deg_to_rad, quat_norm};
use litsled_core::estimator::gravity_from_angles;
use litsled_core::madgwick::MadgwickFilter;

fn feed(f: &mut MadgwickFilter, steps: usize, dt: f32, gx: f32, gy: f32, gz: f32, ax: f32, ay: f32, az: f32) {
    for _ in 0..steps {
        f.set_delta_time(dt);
        f.update_imu(gx, gy, gz, ax, ay, az);
    }
}

#[test]
fn flat_stationary_holds_identity() {
    let mut f = MadgwickFilter::new();
    f.begin(500.0);
    feed(&mut f, 200, 0.002, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

    assert_near(f.get_pitch(), 0.0, 1e-3, "pitch");
    assert_near(f.get_roll(), 0.0, 1e-3, "roll");
    assert_near(f.q0, 1.0, 1e-4, "q0");
    assert_near(f.q1, 0.0, 1e-4, "q1");
    assert_near(f.q2, 0.0, 1e-4, "q2");
    assert_near(f.q3, 0.0, 1e-4, "q3");
    assert_near(quat_norm(&f), 1.0, 1e-4, "norm");
}

#[test]
fn tilted_stationary_converges_to_pitch() {
    let mut f = MadgwickFilter::new();
    f.begin(500.0);
    let pitch_deg = 20.0f32;
    let ax = -deg_to_rad(pitch_deg).sin();
    let az = deg_to_rad(pitch_deg).cos();
    feed(&mut f, 2000, 0.002, 0.0, 0.0, 0.0, ax, 0.0, az);

    assert_near(f.get_pitch(), pitch_deg, 0.25, "pitch");
    assert_near(f.get_roll(), 0.0, 0.25, "roll");
    assert_near(quat_norm(&f), 1.0, 1e-4, "norm");
}

#[test]
fn tilted_stationary_converges_to_negative_roll() {
    let mut f = MadgwickFilter::new();
    f.begin(500.0);
    let roll_deg = -25.0f32;
    let ay = deg_to_rad(roll_deg).sin();
    let az = deg_to_rad(roll_deg).cos();
    feed(&mut f, 2000, 0.002, 0.0, 0.0, 0.0, 0.0, ay, az);

    assert_near(f.get_roll(), roll_deg, 0.25, "roll");
    assert_near(f.get_pitch(), 0.0, 0.25, "pitch");
    assert_near(quat_norm(&f), 1.0, 1e-4, "norm");
}

#[test]
fn feedback_converges_from_displaced_orientation() {
    let mut f = MadgwickFilter::new();
    f.begin(500.0);
    let half = deg_to_rad(45.0) / 2.0;
    f.q0 = half.cos();
    f.q1 = half.sin();
    f.q2 = 0.0;
    f.q3 = 0.0;
    assert_near(f.get_roll(), 45.0, 1e-3, "initial roll");

    feed(&mut f, 2000, 0.002, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

    assert_near(f.get_roll(), 0.0, 0.25, "roll");
    assert_near(f.get_pitch(), 0.0, 0.25, "pitch");
    assert_near(quat_norm(&f), 1.0, 1e-4, "norm");
}

#[test]
fn integrates_gyro_without_accel() {
    let mut f = MadgwickFilter::new();
    f.begin(500.0);
    feed(&mut f, 250, 0.002, 60.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    assert_near(f.get_roll(), 30.0, 0.05, "roll");
    assert_near(f.get_pitch(), 0.0, 0.05, "pitch");
    assert_near(quat_norm(&f), 1.0, 1e-4, "norm");

    let mut g = MadgwickFilter::new();
    g.begin(500.0);
    feed(&mut g, 250, 0.002, 0.0, 60.0, 0.0, 0.0, 0.0, 0.0);
    assert_near(g.get_pitch(), 30.0, 0.05, "pitch");
    assert_near(g.get_roll(), 0.0, 0.05, "roll");
    assert_near(quat_norm(&g), 1.0, 1e-4, "norm");
}

#[test]
fn delta_time_controls_integration() {
    let mut f1 = MadgwickFilter::new();
    let mut f2 = MadgwickFilter::new();
    f1.begin(1000.0);
    f2.begin(500.0);

    feed(&mut f1, 500, 0.001, 0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    feed(&mut f2, 250, 0.002, 0.0, 0.0, 60.0, 0.0, 0.0, 0.0);

    assert_near(f1.get_yaw(), 30.0, 0.05, "yaw f1");
    assert_near(f2.get_yaw(), 30.0, 0.05, "yaw f2");
    assert_near(f1.get_yaw(), f2.get_yaw(), 1e-2, "yaw diff");
}

#[test]
fn gravity_from_quaternion_matches_angle_formula() {
    let mut f = MadgwickFilter::new();
    let n = (0.8f32 * 0.8 + 0.2 * 0.2 + 0.3 * 0.3 + 0.4 * 0.4).sqrt();
    f.q0 = 0.8 / n;
    f.q1 = 0.2 / n;
    f.q2 = -0.3 / n;
    f.q3 = 0.4 / n;

    let (gx, gy, gz) = f.get_gravity();
    let (agx, agy, agz) = gravity_from_angles(f.get_pitch(), f.get_roll());
    let g = litsled_core::estimator::G;

    assert_near(agx / g, gx, 1e-4, "grav x");
    assert_near(agy / g, gy, 1e-4, "grav y");
    assert_near(agz / g, gz, 1e-4, "grav z");
}

#[test]
fn quaternion_stays_normalized_under_large_rates() {
    let mut f = MadgwickFilter::new();
    f.begin(200.0);
    for _ in 0..500 {
        f.set_delta_time(0.005);
        f.update_imu(500.0, -300.0, 800.0, 0.1, -0.2, 0.95);
        assert_near(quat_norm(&f), 1.0, 1e-3, "norm");
    }
}

#[test]
fn pitch_clamps_at_gimbal() {
    let mut f = MadgwickFilter::new();
    f.q0 = 1.0;
    f.q1 = 0.0;
    f.q2 = 1.0;
    f.q3 = 0.0;
    assert_near(f.get_pitch(), 90.0, 1e-4, "pitch +90");

    f.q2 = -1.0;
    assert_near(f.get_pitch(), -90.0, 1e-4, "pitch -90");
}
