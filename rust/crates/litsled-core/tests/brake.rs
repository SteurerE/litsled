mod common;
use common::assert_near;
use litsled_core::brake::*;
use litsled_core::filters::MEDIAN_WINDOW;

fn prime_and_update(d: &mut BrakeDetector, value: f32, now_ms: u32) {
    d.median_filter.buffer = [value; MEDIAN_WINDOW];
    d.median_filter.index = 0;
    d.ema_filter.value = value;
    d.ema_filter.initialized = true;
    d.update(value, now_ms);
}

#[test]
fn idle_and_strict_on_threshold() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, 0.0, 0);
    assert_eq!(d.state, BrakeState::Idle);
    assert!(!d.is_braking);
    assert!(!d.brake_pending);

    // Exactly at the ON threshold is NOT below it (strict < -1.0).
    prime_and_update(&mut d, -1.0, 10);
    assert_eq!(d.state, BrakeState::Idle);

    prime_and_update(&mut d, -1.01, 20);
    assert_eq!(d.state, BrakeState::Pending);
    assert!(d.brake_pending);
    assert!(!d.is_braking);
    assert_eq!(d.state_entry_time, 20);
}

#[test]
fn pending_confirms_at_min_duration() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 100);
    assert_eq!(d.state, BrakeState::Pending);

    prime_and_update(&mut d, -1.5, 149);
    assert_eq!(d.state, BrakeState::Pending);
    assert!(d.brake_pending);

    prime_and_update(&mut d, -1.5, 150);
    assert_eq!(d.state, BrakeState::Braking);
    assert!(d.is_braking);
    assert!(!d.brake_pending);
    assert_eq!(d.brake_start_time, 150);
}

#[test]
fn pending_cancels_if_released_early() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 0);
    assert_eq!(d.state, BrakeState::Pending);

    prime_and_update(&mut d, -0.4, 49);
    assert_eq!(d.state, BrakeState::Idle);
    assert!(!d.brake_pending);
    assert!(!d.is_braking);
}

#[test]
fn off_threshold_is_strict_and_pending_waits_between_thresholds() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 0);
    assert_eq!(d.state, BrakeState::Pending);

    // Exactly at the OFF threshold is NOT above it (strict > -0.5).
    prime_and_update(&mut d, -0.5, 10);
    assert_eq!(d.state, BrakeState::Pending);

    // Stays in PENDING until min duration completes, then brakes.
    prime_and_update(&mut d, -0.5, 50);
    assert_eq!(d.state, BrakeState::Braking);
}

#[test]
fn hold_time_prevents_early_release() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 0);
    prime_and_update(&mut d, -1.5, 50);
    assert_eq!(d.state, BrakeState::Braking);
    assert_eq!(d.brake_start_time, 50);

    prime_and_update(&mut d, -0.2, 1049);
    assert_eq!(d.state, BrakeState::Braking);
    assert!(d.is_braking);

    prime_and_update(&mut d, -0.2, 1050);
    assert_eq!(d.state, BrakeState::Releasing);
    assert_eq!(d.state_entry_time, 1050);
    assert!(!d.is_braking);
    assert!(!d.brake_pending);
}

#[test]
fn releasing_debounce_then_idle() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 0);
    prime_and_update(&mut d, -1.5, 50);
    prime_and_update(&mut d, -0.2, 1050);
    assert_eq!(d.state, BrakeState::Releasing);

    prime_and_update(&mut d, -0.2, 1099);
    assert_eq!(d.state, BrakeState::Releasing);

    prime_and_update(&mut d, -0.2, 1100);
    assert_eq!(d.state, BrakeState::Idle);
    assert!(!d.is_braking);
    assert!(!d.brake_pending);
}

#[test]
fn releasing_reengages_and_keeps_legacy_hold_timer() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 0);
    prime_and_update(&mut d, -1.5, 50);
    prime_and_update(&mut d, -0.2, 1050);
    assert_eq!(d.state, BrakeState::Releasing);

    prime_and_update(&mut d, -1.5, 1070);
    assert_eq!(d.state, BrakeState::Braking);
    assert!(d.is_braking);
    // brake_start_time is intentionally NOT reset on re-engage (matches the
    // original firmware): the hold timer from the first braking still applies.
    assert_eq!(d.brake_start_time, 50);

    prime_and_update(&mut d, -0.2, 1075);
    assert_eq!(d.state, BrakeState::Releasing);
    assert_eq!(d.state_entry_time, 1075);
}

#[test]
fn millis_wraparound() {
    let mut d = BrakeDetector::new();
    let t0: u32 = 0xFFFF_FFF0;

    prime_and_update(&mut d, -1.5, t0);
    assert_eq!(d.state, BrakeState::Pending);
    assert_eq!(d.state_entry_time, t0);

    prime_and_update(&mut d, -1.5, t0.wrapping_add(49));
    assert_eq!(d.state, BrakeState::Pending);

    prime_and_update(&mut d, -1.5, t0.wrapping_add(50));
    assert_eq!(d.state, BrakeState::Braking);
    assert_eq!(d.brake_start_time, t0.wrapping_add(50));

    prime_and_update(&mut d, -0.2, t0.wrapping_add(50 + 999));
    assert_eq!(d.state, BrakeState::Braking);

    prime_and_update(&mut d, -0.2, t0.wrapping_add(50 + 1000));
    assert_eq!(d.state, BrakeState::Releasing);

    prime_and_update(&mut d, -0.2, t0.wrapping_add(50 + 1000 + 49));
    assert_eq!(d.state, BrakeState::Releasing);

    prime_and_update(&mut d, -0.2, t0.wrapping_add(50 + 1000 + 50));
    assert_eq!(d.state, BrakeState::Idle);
}

#[test]
fn single_spike_is_filtered_out() {
    let mut d = BrakeDetector::new();
    let mut t = 0u32;
    for _ in 0..10 {
        d.update(0.0, t);
        t += 2;
    }
    assert_eq!(d.state, BrakeState::Idle);
    assert_near(d.accel_forward_filtered, 0.0, 1e-6, "filtered");

    d.update(-5.0, t);
    assert_eq!(d.state, BrakeState::Idle);
    assert_near(d.accel_forward_filtered, 0.0, 1e-6, "filtered after spike");

    let mut fresh = BrakeDetector::new();
    t = 0;
    for _ in 0..10 {
        fresh.update(0.0, t);
        t += 2;
    }
    for _ in 0..4 {
        fresh.update(-5.0, t);
        t += 2;
    }
    assert_eq!(fresh.state, BrakeState::Pending);
    assert!(fresh.accel_forward_filtered < BRAKE_THRESHOLD_ON);
}

#[test]
fn reset_returns_to_idle_and_zero_filters() {
    let mut d = BrakeDetector::new();
    prime_and_update(&mut d, -1.5, 0);
    prime_and_update(&mut d, -1.5, 50);
    assert_eq!(d.state, BrakeState::Braking);

    d.reset();
    assert_eq!(d.state, BrakeState::Idle);
    assert!(!d.is_braking);
    assert!(!d.brake_pending);
    assert!(!d.ema_filter.initialized);
    assert_near(d.accel_forward_filtered, 0.0, 0.0, "filtered");

    d.update(0.0, 100);
    assert_eq!(d.state, BrakeState::Idle);
}
