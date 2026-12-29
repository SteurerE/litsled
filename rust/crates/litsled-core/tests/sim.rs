mod common;
use common::assert_near;

use litsled_core::brake::{BrakeDetector, BrakeState};
use litsled_core::estimator::{ImuSample, StateEstimator, ACCEL_LSB_PER_G, GYRO_LSB_PER_DPS};
use litsled_core::led::update_rainbow_hue;
use litsled_core::sim::{
    Player, ScenarioId, ACCEL_NOISE_RMS_G, GYRO_BIAS_RESIDUAL_X_DPS, GYRO_BIAS_RESIDUAL_Y_DPS,
    GYRO_BIAS_RESIDUAL_Z_DPS, GYRO_NOISE_RMS_DPS, NUM_SCENARIOS,
};

struct RunResult {
    transitions: Vec<(u32, BrakeState)>,
    hue_steps: Vec<i32>,
    roll_min: f32,
    roll_max: f32,
    pitch_min: f32,
    pitch_max: f32,
}

fn run_scenario(id: ScenarioId, seed: u32) -> RunResult {
    let mut player = Player::new(id, seed);
    let mut est = StateEstimator::new();
    est.begin(500.0);
    est.gyro_bias_x = GYRO_BIAS_RESIDUAL_X_DPS;
    est.gyro_bias_y = GYRO_BIAS_RESIDUAL_Y_DPS;
    est.gyro_bias_z = GYRO_BIAS_RESIDUAL_Z_DPS;
    let mut det = BrakeDetector::new();
    let mut tick: u32 = 0;
    let mut last_led: u32 = 0;
    let mut hue: u16 = 0;
    let mut prev_state = BrakeState::Idle;
    let mut result = RunResult {
        transitions: Vec::new(),
        hue_steps: Vec::new(),
        roll_min: f32::MAX,
        roll_max: f32::MIN,
        pitch_min: f32::MAX,
        pitch_max: f32::MIN,
    };

    while !player.is_done() {
        let t_ms = tick * 2;
        let sample = player.next_sample(0.002);
        est.set_delta_time(0.002);
        let out = est.update(&sample);
        det.update(out.brake_accel_x, out.forward_speed, t_ms);

        let pitch = est.pitch();
        let roll = est.roll();
        result.roll_min = result.roll_min.min(roll);
        result.roll_max = result.roll_max.max(roll);
        result.pitch_min = result.pitch_min.min(pitch);
        result.pitch_max = result.pitch_max.max(pitch);

        if det.state != prev_state {
            result.transitions.push((t_ms, det.state));
            prev_state = det.state;
        }

        if t_ms - last_led >= 20 {
            last_led = t_ms;
            let before = hue;
            update_rainbow_hue(&mut hue, pitch);
            let delta = hue.wrapping_sub(before) as i16 as i32;
            result.hue_steps.push(delta);
        }
        tick += 1;
    }
    result
}

#[test]
fn noise_rms_matches_datasheet_and_is_deterministic() {
    let mut p1 = Player::new(ScenarioId::FlatIdle, 0x1234_5678);
    let mut p2 = Player::new(ScenarioId::FlatIdle, 0x1234_5678);
    let mut p3 = Player::new(ScenarioId::FlatIdle, 0x8765_4321);

    for _ in 0..100 {
        assert_eq!(p1.next_sample(0.002), p2.next_sample(0.002));
    }
    assert_ne!(p1.next_sample(0.002), p3.next_sample(0.002));

    let mut a = Player::new(ScenarioId::FlatIdle, 111);
    let mut b = Player::new(ScenarioId::FlatIdle, 222);
    let n = 4000usize;
    let mut sum_sq = [0.0f64; 6];
    for _ in 0..n {
        let sa = a.next_sample(0.002);
        let sb = b.next_sample(0.002);
        let da = [
            (sa.ax - sb.ax) as f64,
            (sa.ay - sb.ay) as f64,
            (sa.az - sb.az) as f64,
        ];
        let dg = [
            (sa.gx - sb.gx) as f64,
            (sa.gy - sb.gy) as f64,
            (sa.gz - sb.gz) as f64,
        ];
        for i in 0..3 {
            sum_sq[i] += da[i] * da[i];
            sum_sq[3 + i] += dg[i] * dg[i];
        }
    }
    let accel_expected = (ACCEL_NOISE_RMS_G * ACCEL_LSB_PER_G) as f64;
    let gyro_expected = (GYRO_NOISE_RMS_DPS * GYRO_LSB_PER_DPS) as f64;
    // The difference of two independent noise draws has twice the variance;
    // divide by 2 to recover the per-sample RMS.
    for i in 0..3 {
        let rms = (sum_sq[i] / (2.0 * n as f64)).sqrt();
        assert!(
            rms > 0.7 * accel_expected && rms < 1.35 * accel_expected,
            "accel axis {i} RMS {rms} vs expected {accel_expected}"
        );
        let rms_g = (sum_sq[3 + i] / (2.0 * n as f64)).sqrt();
        assert!(
            rms_g > 0.7 * gyro_expected && rms_g < 1.35 * gyro_expected,
            "gyro axis {i} RMS {rms_g} vs expected {gyro_expected}"
        );
    }
}

fn mean_raw(acc: &mut Player, skip: usize, count: usize) -> ImuSample {
    let mut sums = [0f64; 6];
    for _ in 0..skip {
        acc.next_sample(0.002);
    }
    for _ in 0..count {
        let s = acc.next_sample(0.002);
        sums[0] += s.ax as f64;
        sums[1] += s.ay as f64;
        sums[2] += s.az as f64;
        sums[3] += s.gx as f64;
        sums[4] += s.gy as f64;
        sums[5] += s.gz as f64;
    }
    let c = count as f64;
    ImuSample {
        ax: (sums[0] / c) as i16,
        ay: (sums[1] / c) as i16,
        az: (sums[2] / c) as i16,
        gx: (sums[3] / c) as i16,
        gy: (sums[4] / c) as i16,
        gz: (sums[5] / c) as i16,
    }
}

#[test]
fn raw_gravity_matches_kinematics() {
    // DownhillSteepUphill: pitch 25 deg, roll 0 during 1000..4000 ms.
    let mut p = Player::new(ScenarioId::DownhillSteepUphill, 7);
    let s = mean_raw(&mut p, 500 + 50, 100);
    let exp_ax = (-25.0f32.to_radians().sin() * 16384.0) as f32;
    let exp_az = (25.0f32.to_radians().cos() * 16384.0) as f32;
    assert_near(s.ax as f32, exp_ax, 250.0, "pitch raw ax");
    assert_near(s.ay as f32, 0.0, 200.0, "pitch raw ay");
    assert_near(s.az as f32, exp_az, 250.0, "pitch raw az");

    // Carve: pitch 15 deg, roll +12 deg held during 2000..2500 ms.
    let mut c = Player::new(ScenarioId::Carve, 9);
    let s = mean_raw(&mut c, 1000 + 50, 100);
    let pitch = 15.0f32.to_radians();
    let roll = 12.0f32.to_radians();
    let exp_ax = -pitch.sin() * 16384.0;
    let exp_ay = roll.sin() * pitch.cos() * 16384.0;
    let exp_az = roll.cos() * pitch.cos() * 16384.0;
    assert_near(s.ax as f32, exp_ax, 350.0, "roll raw ax");
    assert_near(s.ay as f32, exp_ay, 350.0, "roll raw ay");
    assert_near(s.az as f32, exp_az, 350.0, "roll raw az");
}

#[test]
fn flat_idle_stays_idle_with_slow_rainbow() {
    let r = run_scenario(ScenarioId::FlatIdle, 42);
    assert!(r.transitions.is_empty(), "unexpected {:?}", r.transitions);
    let steady: Vec<i32> = r.hue_steps.iter().skip(5).copied().collect();
    let avg = steady.iter().sum::<i32>() as f32 / steady.len() as f32;
    assert_near(avg, 30.0, 3.0, "flat_idle hue step");
}

#[test]
fn downhill_mild_speeds_up_rainbow_without_braking() {
    let r = run_scenario(ScenarioId::DownhillMild, 43);
    assert!(r.transitions.is_empty(), "unexpected {:?}", r.transitions);
    assert!(r.pitch_max > 7.0 && r.pitch_max < 9.0, "pitch max {}", r.pitch_max);
    // Steady downhill window (after pitch settles, around 2-4 s = steps 100-200).
    let window = &r.hue_steps[100..200];
    let avg = window.iter().sum::<i32>() as f32 / window.len() as f32;
    assert_near(avg, 78.0, 6.0, "downhill_mild hue step");
}

#[test]
fn steep_downhill_clamps_and_uphill_reverses_rainbow() {
    let r = run_scenario(ScenarioId::DownhillSteepUphill, 44);
    assert!(r.transitions.is_empty(), "unexpected {:?}", r.transitions);
    // Around t = 2 s (step 100) pitch is +25 -> clamped +150.
    let window = &r.hue_steps[100..180];
    let avg = window.iter().sum::<i32>() as f32 / window.len() as f32;
    assert_near(avg, 150.0, 1.0, "steep downhill hue step");
    // Around t = 7 s (step 350..420) pitch is -30 -> clamped -150.
    let window = &r.hue_steps[350..420];
    let avg = window.iter().sum::<i32>() as f32 / window.len() as f32;
    assert_near(avg, -150.0, 1.0, "uphill hue step");
    assert!(r.pitch_max > 20.0, "pitch max {}", r.pitch_max);
    assert!(r.pitch_min < -25.0, "pitch min {}", r.pitch_min);
}

fn assert_brake_timeline(id: ScenarioId, seed: u32) {
    let r = run_scenario(id, seed);
    let states: Vec<BrakeState> = r.transitions.iter().map(|(_, s)| *s).collect();
    assert_eq!(
        states,
        vec![
            BrakeState::Pending,
            BrakeState::Braking,
            BrakeState::Releasing,
            BrakeState::Idle
        ],
        "{:?} transitions: {:?}",
        id.name(),
        r.transitions
    );
    let t_pending = r.transitions[0].0;
    let t_braking = r.transitions[1].0;
    let t_releasing = r.transitions[2].0;
    let t_idle = r.transitions[3].0;
    assert!(
        (1500..1700).contains(&t_pending),
        "pending at {t_pending}"
    );
    let confirm = t_braking - t_pending;
    assert!((50..110).contains(&confirm), "confirm delay {confirm}ms");
    let hold = t_releasing - t_braking;
    assert!((1000..1120).contains(&hold), "hold time {hold}ms");
    let debounce = t_idle - t_releasing;
    assert!((50..120).contains(&debounce), "debounce {debounce}ms");
}

#[test]
fn soft_brake_and_hard_brake_timelines() {
    assert_brake_timeline(ScenarioId::SoftBrake, 45);
    assert_brake_timeline(ScenarioId::HardBrake, 46);
}

#[test]
fn threshold_edge_never_brakes_and_cancels_pending() {
    let r = run_scenario(ScenarioId::ThresholdEdge, 47);
    assert!(
        !r.transitions.iter().any(|(_, s)| *s == BrakeState::Braking || *s == BrakeState::Releasing),
        "must never brake: {:?}",
        r.transitions
    );
    // The -1.5 dip around 2.8 s must enter PENDING and return to IDLE within
    // 50 ms (cancelled before confirmation).
    let states: Vec<BrakeState> = r.transitions.iter().map(|(_, s)| *s).collect();
    assert_eq!(states, vec![BrakeState::Pending, BrakeState::Idle]);
    let dt = r.transitions[1].0 - r.transitions[0].0;
    assert!(dt < 50, "pending should cancel before 50 ms, got {dt}");
}

#[test]
fn reverse_motion_never_brakes() {
    let r = run_scenario(ScenarioId::ReverseMotion, 51);
    assert!(r.transitions.is_empty(), "unexpected {:?}", r.transitions);
}

#[test]
fn bump_train_is_rejected_and_stays_idle() {
    let r = run_scenario(ScenarioId::BumpRejection, 48);
    assert!(r.transitions.is_empty(), "unexpected {:?}", r.transitions);
}

#[test]
fn carve_roll_is_tracked_without_braking() {
    let r = run_scenario(ScenarioId::Carve, 49);
    assert!(r.transitions.is_empty(), "unexpected {:?}", r.transitions);
    assert!(r.roll_max > 8.0 && r.roll_max < 15.0, "roll max {}", r.roll_max);
    assert!(r.roll_min < -8.0 && r.roll_min > -15.0, "roll min {}", r.roll_min);
    assert!(r.pitch_max > 12.0 && r.pitch_max < 18.0, "pitch max {}", r.pitch_max);
}

#[test]
fn full_run_timeline() {
    let r = run_scenario(ScenarioId::FullRun, 50);
    let states: Vec<BrakeState> = r.transitions.iter().map(|(_, s)| *s).collect();
    assert_eq!(
        states,
        vec![
            BrakeState::Pending,
            BrakeState::Braking,
            BrakeState::Releasing,
            BrakeState::Idle
        ],
        "full_run transitions: {:?}",
        r.transitions
    );
    let t_pending = r.transitions[0].0;
    let t_braking = r.transitions[1].0;
    let t_releasing = r.transitions[2].0;
    assert!((7000..7300).contains(&t_pending), "pending at {t_pending}");
    assert!(t_braking >= t_pending + 50);
    assert!(t_releasing - t_braking >= 1000);
    assert!(r.pitch_max > 18.0, "pitch max {}", r.pitch_max);
    assert!(r.pitch_min < -13.0, "pitch min {}", r.pitch_min);
}

#[test]
fn all_scenarios_have_names_durations_and_deterministic_samples() {
    let mut names = [""; NUM_SCENARIOS];
    for i in 0..NUM_SCENARIOS {
        let id = ScenarioId::from_index(i).unwrap();
        names[i] = id.name();
        assert!(id.duration_ms() >= 5_000);
        let mut a = Player::new(id, 0xABCD_0000 ^ i as u32);
        let mut b = Player::new(id, 0xABCD_0000 ^ i as u32);
        for _ in 0..200 {
            assert_eq!(a.next_sample(0.002), b.next_sample(0.002));
        }
        // Drain the rest of the scenario without panics / out-of-range values
        // (all fields are i16 by type).
        while !a.is_done() {
            let _ = a.next_sample(0.002);
        }
        assert!(a.is_done());
    }
    for i in 0..NUM_SCENARIOS {
        for j in (i + 1)..NUM_SCENARIOS {
            assert_ne!(names[i], names[j]);
        }
    }
    assert!(ScenarioId::from_index(NUM_SCENARIOS).is_none());
}


