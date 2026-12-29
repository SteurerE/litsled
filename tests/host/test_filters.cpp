#include <math.h>

#include "logic/filters.h"
#include "logic/state_estimator.h"
#include "test_framework.h"

namespace {

constexpr float PI = 3.14159265358979323846f;
float degToRad(float deg) { return deg * PI / 180.0f; }

}  // namespace

// ============== Median filter ==============

TEST_CASE(median_startup_uses_zero_initialized_buffer) {
    MedianFilter f;
    // Buffer starts as [0,0,0,0,0].
    CHECK_NEAR(f.update(1.0f), 0.0f, 0.0f);
    CHECK_NEAR(f.update(2.0f), 0.0f, 0.0f);
    CHECK_NEAR(f.update(3.0f), 1.0f, 0.0f);
    CHECK_NEAR(f.update(4.0f), 2.0f, 0.0f);
    CHECK_NEAR(f.update(5.0f), 3.0f, 0.0f);
}

TEST_CASE(median_rejects_spikes_and_preserves_step_edges) {
    MedianFilter f;
    CHECK_NEAR(f.update(1.0f), 0.0f, 0.0f);
    CHECK_NEAR(f.update(1.0f), 0.0f, 0.0f);
    CHECK_NEAR(f.update(1.0f), 1.0f, 0.0f);
    CHECK_NEAR(f.update(1.0f), 1.0f, 0.0f);
    CHECK_NEAR(f.update(1.0f), 1.0f, 0.0f);

    // Single positive spike is ignored.
    CHECK_NEAR(f.update(100.0f), 1.0f, 0.0f);
    CHECK_NEAR(f.update(1.0f), 1.0f, 0.0f);
    CHECK_NEAR(f.update(1.0f), 1.0f, 0.0f);

    // Single negative spike is ignored.
    CHECK_NEAR(f.update(-100.0f), 1.0f, 0.0f);

    // A real step passes after 3 of 5 samples (window wraparound).
    MedianFilter s;
    CHECK_NEAR(s.update(-2.0f), 0.0f, 0.0f);
    CHECK_NEAR(s.update(-2.0f), 0.0f, 0.0f);
    CHECK_NEAR(s.update(-2.0f), -2.0f, 0.0f);
    CHECK_NEAR(s.update(-2.0f), -2.0f, 0.0f);
    CHECK_NEAR(s.update(-2.0f), -2.0f, 0.0f);
    CHECK_NEAR(s.update(5.0f), -2.0f, 0.0f);
    CHECK_NEAR(s.update(5.0f), -2.0f, 0.0f);
    CHECK_NEAR(s.update(5.0f), 5.0f, 0.0f);
    CHECK_NEAR(s.update(5.0f), 5.0f, 0.0f);
    CHECK_NEAR(s.update(5.0f), 5.0f, 0.0f);
}

TEST_CASE(median_orders_negative_values_and_reset) {
    MedianFilter f;
    const float values[] = {-3.0f, -1.0f, -2.0f, -5.0f, -4.0f};
    for (int i = 0; i < 5; i++) f.update(values[i]);
    // Window is [-3,-1,-2,-5,-4] -> sorted [-5,-4,-3,-2,-1] -> median -3.
    CHECK_NEAR(f.update(-3.0f), -3.0f, 0.0f);

    f.reset();
    CHECK_NEAR(f.update(7.0f), 0.0f, 0.0f);  // reset returns to zero buffer
}

// ============== EMA filter ==============

TEST_CASE(ema_initializes_to_first_sample) {
    EmaFilter f(0.15f);
    CHECK(!f.initialized);
    CHECK_NEAR(f.update(2.0f), 2.0f, 0.0f);
    CHECK(f.initialized);
    // 0.15*4 + 0.85*2 = 2.3
    CHECK_NEAR(f.update(4.0f), 2.3f, 1e-6f);
    // 0.15*4 + 0.85*2.3 = 2.555
    CHECK_NEAR(f.update(4.0f), 2.555f, 1e-5f);
}

TEST_CASE(ema_step_response_and_reset) {
    EmaFilter f(0.15f);
    f.update(0.0f);

    float value = 0.0f;
    for (int i = 0; i < 10; i++) {
        value = f.update(1.0f);
        CHECK(value <= 1.0f);
        CHECK(value >= 0.0f);
    }
    // After 10 steps: 1 - 0.85^10 = 0.8031259...
    CHECK_NEAR(value, 0.8031259f, 1e-5f);

    f.reset();
    CHECK(!f.initialized);
    CHECK_NEAR(f.update(3.0f), 3.0f, 0.0f);
}

// ============== State estimator ==============

TEST_CASE(state_estimator_scales_raw_counts_with_bias) {
    state_estimator::ImuSample raw = {16384, -8192, 16384, 262, -131, 0};
    const state_estimator::ScaledMotion s =
        state_estimator::scaleRawMotion(raw, 1.0f, 0.0f, 0.5f);

    CHECK_NEAR(s.ax_g, 1.0f, 0.0f);
    CHECK_NEAR(s.ay_g, -0.5f, 0.0f);
    CHECK_NEAR(s.az_g, 1.0f, 0.0f);
    CHECK_NEAR(s.gx_dps, 1.0f, 1e-5f);
    CHECK_NEAR(s.gy_dps, -1.0f, 1e-5f);
    CHECK_NEAR(s.gz_dps, -0.5f, 1e-5f);
}

TEST_CASE(state_estimator_gravity_from_angles) {
    float gx, gy, gz;
    state_estimator::gravityFromAngles(20.0f, 0.0f, gx, gy, gz);
    CHECK_NEAR(gx, -sinf(degToRad(20.0f)) * 9.81f, 1e-4f);
    CHECK_NEAR(gy, 0.0f, 1e-4f);
    CHECK_NEAR(gz, cosf(degToRad(20.0f)) * 9.81f, 1e-4f);

    state_estimator::gravityFromAngles(0.0f, -30.0f, gx, gy, gz);
    CHECK_NEAR(gx, 0.0f, 1e-4f);
    CHECK_NEAR(gy, sinf(degToRad(-30.0f)) * 9.81f, 1e-4f);
    CHECK_NEAR(gz, cosf(degToRad(-30.0f)) * 9.81f, 1e-4f);
}

TEST_CASE(state_estimator_stationary_flat_removes_gravity) {
    state_estimator::StateEstimator est;
    est.begin(500.0f);

    state_estimator::AttitudeSample out{};
    for (int i = 0; i < 200; i++) {
        est.setDeltaTime(0.002f);
        out = est.update({0, 0, 16384, 0, 0, 0});
    }

    CHECK_NEAR(out.pitch, 0.0f, 0.1f);
    CHECK_NEAR(out.roll, 0.0f, 0.1f);
    CHECK_NEAR(out.gravityX, 0.0f, 0.01f);
    CHECK_NEAR(out.gravityZ, 9.81f, 1e-3f);
    CHECK_NEAR(out.accelX, 0.0f, 0.01f);
    CHECK_NEAR(out.accelY, 0.0f, 0.01f);
    CHECK_NEAR(out.accelZ, 0.0f, 0.01f);
}

TEST_CASE(state_estimator_stationary_pitch_removes_gravity) {
    state_estimator::StateEstimator est;
    est.begin(500.0f);

    const float pitchDeg = 20.0f;
    const int16_t ax = (int16_t)lroundf(-sinf(degToRad(pitchDeg)) * 16384.0f);
    const int16_t az = (int16_t)lroundf(cosf(degToRad(pitchDeg)) * 16384.0f);

    state_estimator::AttitudeSample out{};
    for (int i = 0; i < 2500; i++) {
        est.setDeltaTime(0.002f);
        out = est.update({ax, 0, az, 0, 0, 0});
    }

    // The filter has a slow ~0.2 deg oscillation around the true angle (large
    // fixed beta of 1.0); it settles to within a quarter degree.
    CHECK_NEAR(out.pitch, pitchDeg, 0.25f);
    CHECK_NEAR(out.roll, 0.0f, 0.1f);
    CHECK_NEAR(out.gravityX, -sinf(degToRad(pitchDeg)) * 9.81f, 0.05f);
    CHECK_NEAR(out.gravityZ, cosf(degToRad(pitchDeg)) * 9.81f, 0.02f);
    CHECK_NEAR(out.accelX, 0.0f, 0.06f);
    CHECK_NEAR(out.accelZ, 0.0f, 0.02f);
}

TEST_CASE(state_estimator_applies_gyro_bias) {
    state_estimator::StateEstimator est;
    est.begin(500.0f);
    est.gyroBiasX = 2.0f;
    est.gyroBiasY = -1.0f;
    est.gyroBiasZ = 0.0f;

    // Raw gyro counts exactly equal to the bias -> corrected rate is zero.
    const int16_t gx = 262;   // 2.0 dps * 131 LSB/(deg/s)
    const int16_t gy = -131;  // -1.0 dps * 131 LSB/(deg/s)
    const int16_t gz = 0;

    state_estimator::AttitudeSample out{};
    for (int i = 0; i < 2500; i++) {
        est.setDeltaTime(0.002f);
        out = est.update({0, 0, 16384, gx, gy, gz});
    }
    CHECK_NEAR(out.pitch, 0.0f, 0.05f);
    CHECK_NEAR(out.roll, 0.0f, 0.05f);

    // Nonzero uncorrected rate rotates the estimate: 10 deg/s around X for 0.5 s.
    state_estimator::StateEstimator drift;
    drift.begin(500.0f);
    const int16_t gx10 = (int16_t)lroundf(10.0f * 131.0f);
    for (int i = 0; i < 250; i++) {
        drift.setDeltaTime(0.002f);
        out = drift.update({0, 0, 0, gx10, 0, 0});  // zero accel: no feedback
    }
    CHECK_NEAR(out.roll, 5.0f, 0.1f);
}
