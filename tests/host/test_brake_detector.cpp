#include <stdint.h>

#include "logic/brake_detector.h"
#include "test_framework.h"

namespace {

void primeAndUpdateWithSpeed(BrakeDetector& d, float value, uint32_t nowMs, float speed) {
    for (uint8_t i = 0; i < MedianFilter::WINDOW; i++) {
        d.medianFilter.buffer[i] = value;
    }
    d.medianFilter.index = 0;
    d.emaFilter.value = value;
    d.emaFilter.initialized = true;
    d.update(value, speed, nowMs);
}

void primeAndUpdate(BrakeDetector& d, float value, uint32_t nowMs) {
    primeAndUpdateWithSpeed(d, value, nowMs, 10.0f);
}

}  // namespace

TEST_CASE(brake_idle_and_strict_on_threshold) {
    BrakeDetector d;
    primeAndUpdate(d, 0.0f, 0);
    CHECK_EQ(d.state, BrakeState::IDLE);
    CHECK(!d.isBraking);
    CHECK(!d.brakePending);

    // Exactly at the ON threshold is NOT below it (strict < -1.0).
    primeAndUpdate(d, -1.0f, 10);
    CHECK_EQ(d.state, BrakeState::IDLE);

    primeAndUpdate(d, -1.01f, 20);
    CHECK_EQ(d.state, BrakeState::PENDING);
    CHECK(d.brakePending);
    CHECK(!d.isBraking);
    CHECK_EQ(d.stateEntryTime, 20u);
}

TEST_CASE(brake_pending_confirms_at_min_duration) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 100);
    CHECK_EQ(d.state, BrakeState::PENDING);

    primeAndUpdate(d, -1.5f, 149);
    CHECK_EQ(d.state, BrakeState::PENDING);
    CHECK(d.brakePending);

    primeAndUpdate(d, -1.5f, 150);
    CHECK_EQ(d.state, BrakeState::BRAKING);
    CHECK(d.isBraking);
    CHECK(!d.brakePending);
    CHECK_EQ(d.brakeStartTime, 150u);
}

TEST_CASE(brake_pending_cancels_if_released_early) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 0);
    CHECK_EQ(d.state, BrakeState::PENDING);

    primeAndUpdate(d, -0.4f, 49);
    CHECK_EQ(d.state, BrakeState::IDLE);
    CHECK(!d.brakePending);
    CHECK(!d.isBraking);
}

TEST_CASE(brake_off_threshold_is_strict_and_pending_waits_between_thresholds) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 0);
    CHECK_EQ(d.state, BrakeState::PENDING);

    // Exactly at the OFF threshold is NOT above it (strict > -0.5).
    primeAndUpdate(d, -0.5f, 10);
    CHECK_EQ(d.state, BrakeState::PENDING);

    // Stays in PENDING until min duration completes, then brakes.
    primeAndUpdate(d, -0.5f, 50);
    CHECK_EQ(d.state, BrakeState::BRAKING);
}

TEST_CASE(brake_hold_time_prevents_early_release) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 0);
    primeAndUpdate(d, -1.5f, 50);
    CHECK_EQ(d.state, BrakeState::BRAKING);
    CHECK_EQ(d.brakeStartTime, 50u);

    // Above release threshold, but hold time (1000 ms) not yet elapsed.
    primeAndUpdate(d, -0.2f, 1049);
    CHECK_EQ(d.state, BrakeState::BRAKING);
    CHECK(d.isBraking);

    primeAndUpdate(d, -0.2f, 1050);
    CHECK_EQ(d.state, BrakeState::RELEASING);
    CHECK_EQ(d.stateEntryTime, 1050u);
    CHECK(!d.isBraking);
    CHECK(!d.brakePending);
}

TEST_CASE(brake_releasing_debounce_then_idle) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 0);
    primeAndUpdate(d, -1.5f, 50);
    primeAndUpdate(d, -0.2f, 1050);
    CHECK_EQ(d.state, BrakeState::RELEASING);

    primeAndUpdate(d, -0.2f, 1099);
    CHECK_EQ(d.state, BrakeState::RELEASING);

    primeAndUpdate(d, -0.2f, 1100);
    CHECK_EQ(d.state, BrakeState::IDLE);
    CHECK(!d.isBraking);
    CHECK(!d.brakePending);
}

TEST_CASE(brake_releasing_reengages_and_keeps_legacy_hold_timer) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 0);
    primeAndUpdate(d, -1.5f, 50);
    primeAndUpdate(d, -0.2f, 1050);
    CHECK_EQ(d.state, BrakeState::RELEASING);

    // Dip below ON threshold during debounce -> back to BRAKING immediately.
    primeAndUpdate(d, -1.5f, 1070);
    CHECK_EQ(d.state, BrakeState::BRAKING);
    CHECK(d.isBraking);
    // brakeStartTime is intentionally NOT reset on re-engage (matches the
    // original firmware): the hold timer from the first braking still applies.
    CHECK_EQ(d.brakeStartTime, 50u);

    // Because brakeStartTime is the old timestamp, hold time is already
    // satisfied and an above-OFF sample moves directly to RELEASING.
    primeAndUpdate(d, -0.2f, 1075);
    CHECK_EQ(d.state, BrakeState::RELEASING);
    CHECK_EQ(d.stateEntryTime, 1075u);
}

TEST_CASE(brake_millis_wraparound) {
    BrakeDetector d;
    const uint32_t t0 = 0xFFFFFFF0u;

    primeAndUpdate(d, -1.5f, t0);
    CHECK_EQ(d.state, BrakeState::PENDING);
    CHECK_EQ(d.stateEntryTime, t0);

    primeAndUpdate(d, -1.5f, (uint32_t)(t0 + 49u));
    CHECK_EQ(d.state, BrakeState::PENDING);

    primeAndUpdate(d, -1.5f, (uint32_t)(t0 + 50u));
    CHECK_EQ(d.state, BrakeState::BRAKING);
    CHECK_EQ(d.brakeStartTime, (uint32_t)(t0 + 50u));

    primeAndUpdate(d, -0.2f, (uint32_t)(t0 + 50u + 999u));
    CHECK_EQ(d.state, BrakeState::BRAKING);

    primeAndUpdate(d, -0.2f, (uint32_t)(t0 + 50u + 1000u));
    CHECK_EQ(d.state, BrakeState::RELEASING);

    primeAndUpdate(d, -0.2f, (uint32_t)(t0 + 50u + 1000u + 49u));
    CHECK_EQ(d.state, BrakeState::RELEASING);

    primeAndUpdate(d, -0.2f, (uint32_t)(t0 + 50u + 1000u + 50u));
    CHECK_EQ(d.state, BrakeState::IDLE);
}

TEST_CASE(brake_single_spike_is_filtered_out) {
    BrakeDetector d;
    uint32_t t = 0;
    for (int i = 0; i < 10; i++) {
        d.update(0.0f, 10.0f, t);
        t += 2;
    }
    CHECK_EQ(d.state, BrakeState::IDLE);
    CHECK_NEAR(d.accelForwardFiltered, 0.0f, 1e-6f);

    // Single large negative spike must not trigger anything (median rejects).
    d.update(-5.0f, 10.0f, t);
    t += 2;
    CHECK_EQ(d.state, BrakeState::IDLE);
    CHECK_NEAR(d.accelForwardFiltered, 0.0f, 1e-6f);

    // But a sustained deceleration does cross the threshold through filters.
    BrakeDetector fresh;
    t = 0;
    for (int i = 0; i < 10; i++) {
        fresh.update(0.0f, 10.0f, t);
        t += 2;
    }
    for (int i = 0; i < 4; i++) {
        fresh.update(-5.0f, 10.0f, t);
        t += 2;
    }
    CHECK_EQ(fresh.state, BrakeState::PENDING);
    CHECK(fresh.accelForwardFiltered < BRAKE_THRESHOLD_ON);
}

TEST_CASE(brake_reset_returns_to_idle_and_zero_filters) {
    BrakeDetector d;
    primeAndUpdate(d, -1.5f, 0);
    primeAndUpdate(d, -1.5f, 50);
    CHECK_EQ(d.state, BrakeState::BRAKING);

    d.reset();
    CHECK_EQ(d.state, BrakeState::IDLE);
    CHECK(!d.isBraking);
    CHECK(!d.brakePending);
    CHECK(!d.emaFilter.initialized);
    CHECK_NEAR(d.accelForwardFiltered, 0.0f, 0.0f);

    d.update(0.0f, 0.0f, 100);
    CHECK_EQ(d.state, BrakeState::IDLE);
}

// ============== Forward-motion gate ==============

TEST_CASE(brake_negative_accel_from_rest_does_not_brake) {
    BrakeDetector d;
    uint32_t t = 0;
    for (int i = 0; i < 100; i++) {
        for (uint8_t k = 0; k < MedianFilter::WINDOW; k++) d.medianFilter.buffer[k] = -3.0f;
        d.medianFilter.index = 0;
        d.emaFilter.value = -3.0f;
        d.emaFilter.initialized = true;
        d.update(-3.0f, 0.0f, t);
        CHECK_EQ(d.state, BrakeState::IDLE);
        t += 2;
    }
}

TEST_CASE(brake_backward_motion_deceleration_does_not_brake) {
    BrakeDetector d;
    uint32_t t = 0;
    for (int i = 0; i < 100; i++) {
        primeAndUpdateWithSpeed(d, -3.0f, t, -2.0f);
        CHECK_EQ(d.state, BrakeState::IDLE);
        t += 2;
    }
}

TEST_CASE(brake_speed_boundary_arms_at_min_forward_speed) {
    BrakeDetector below;
    primeAndUpdateWithSpeed(below, -1.5f, 0, 0.49f);
    CHECK_EQ(below.state, BrakeState::IDLE);

    BrakeDetector at;
    primeAndUpdateWithSpeed(at, -1.5f, 0, 0.5f);
    CHECK_EQ(at.state, BrakeState::PENDING);
}

TEST_CASE(brake_forward_speed_then_brake_triggers) {
    BrakeDetector d;
    uint32_t t = 0;
    bool sawPending = false;
    bool sawBraking = false;
    for (int i = 0; i < 60; i++) {
        primeAndUpdateWithSpeed(d, -3.0f, t, 1.5f);
        if (d.state == BrakeState::PENDING) sawPending = true;
        if (d.state == BrakeState::BRAKING) sawBraking = true;
        t += 2;
    }
    CHECK(sawPending);
    CHECK(sawBraking);
}

TEST_CASE(brake_latched_when_speed_drops) {
    BrakeDetector d;
    primeAndUpdateWithSpeed(d, -1.5f, 0, 10.0f);
    primeAndUpdateWithSpeed(d, -1.5f, 50, 10.0f);
    CHECK_EQ(d.state, BrakeState::BRAKING);

    primeAndUpdateWithSpeed(d, -0.2f, 1049, 0.0f);
    CHECK_EQ(d.state, BrakeState::BRAKING);
    primeAndUpdateWithSpeed(d, -0.2f, 1050, 0.0f);
    CHECK_EQ(d.state, BrakeState::RELEASING);
    primeAndUpdateWithSpeed(d, -0.2f, 1100, 0.0f);
    CHECK_EQ(d.state, BrakeState::IDLE);
}
