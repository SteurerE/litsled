#include <math.h>

#include "logic/madgwick.h"
#include "logic/state_estimator.h"
#include "test_framework.h"

namespace {

constexpr float PI = 3.14159265358979323846f;
float degToRad(float deg) { return deg * PI / 180.0f; }

float quatNorm(const MadgwickFilter& f) {
    return sqrtf(f.q0 * f.q0 + f.q1 * f.q1 + f.q2 * f.q2 + f.q3 * f.q3);
}

void feedMadgwick(MadgwickFilter& f, int steps, float dt, float gx, float gy, float gz, float ax,
                  float ay, float az) {
    for (int i = 0; i < steps; i++) {
        f.setDeltaTime(dt);
        f.updateIMU(gx, gy, gz, ax, ay, az);
    }
}

}  // namespace

TEST_CASE(madgwick_flat_stationary_holds_identity) {
    MadgwickFilter f;
    f.begin(500.0f);
    feedMadgwick(f, 200, 0.002f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);

    CHECK_NEAR(f.getPitch(), 0.0f, 1e-3f);
    CHECK_NEAR(f.getRoll(), 0.0f, 1e-3f);
    CHECK_NEAR(f.q0, 1.0f, 1e-4f);
    CHECK_NEAR(f.q1, 0.0f, 1e-4f);
    CHECK_NEAR(f.q2, 0.0f, 1e-4f);
    CHECK_NEAR(f.q3, 0.0f, 1e-4f);
    CHECK_NEAR(quatNorm(f), 1.0f, 1e-4f);
}

TEST_CASE(madgwick_tilted_stationary_converges_to_pitch) {
    MadgwickFilter f;
    f.begin(500.0f);

    const float pitchDeg = 20.0f;
    const float ax = -sinf(degToRad(pitchDeg));
    const float az = cosf(degToRad(pitchDeg));
    feedMadgwick(f, 2000, 0.002f, 0.0f, 0.0f, 0.0f, ax, 0.0f, az);

    CHECK_NEAR(f.getPitch(), pitchDeg, 0.25f);
    CHECK_NEAR(f.getRoll(), 0.0f, 0.25f);
    CHECK_NEAR(quatNorm(f), 1.0f, 1e-4f);
}

TEST_CASE(madgwick_tilted_stationary_converges_to_negative_roll) {
    MadgwickFilter f;
    f.begin(500.0f);

    const float rollDeg = -25.0f;
    const float ay = sinf(degToRad(rollDeg));
    const float az = cosf(degToRad(rollDeg));
    feedMadgwick(f, 2000, 0.002f, 0.0f, 0.0f, 0.0f, 0.0f, ay, az);

    CHECK_NEAR(f.getRoll(), rollDeg, 0.25f);
    CHECK_NEAR(f.getPitch(), 0.0f, 0.25f);
    CHECK_NEAR(quatNorm(f), 1.0f, 1e-4f);
}

TEST_CASE(madgwick_feedback_converges_from_displaced_orientation) {
    MadgwickFilter f;
    f.begin(500.0f);

    // Start at 45 deg roll, then feed flat gravity; filter must converge back.
    const float half = degToRad(45.0f) / 2.0f;
    f.q0 = cosf(half);
    f.q1 = sinf(half);
    f.q2 = 0.0f;
    f.q3 = 0.0f;
    CHECK_NEAR(f.getRoll(), 45.0f, 1e-3f);

    feedMadgwick(f, 2000, 0.002f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);

    CHECK_NEAR(f.getRoll(), 0.0f, 0.25f);
    CHECK_NEAR(f.getPitch(), 0.0f, 0.25f);
    CHECK_NEAR(quatNorm(f), 1.0f, 1e-4f);
}

TEST_CASE(madgwick_integrates_gyro_without_accel) {
    MadgwickFilter f;
    f.begin(500.0f);

    // 60 deg/s around X for 0.5 s -> 30 deg roll; zero accel skips feedback.
    feedMadgwick(f, 250, 0.002f, 60.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    CHECK_NEAR(f.getRoll(), 30.0f, 0.05f);
    CHECK_NEAR(f.getPitch(), 0.0f, 0.05f);
    CHECK_NEAR(quatNorm(f), 1.0f, 1e-4f);

    // 60 deg/s around Y for 0.5 s -> 30 deg pitch.
    MadgwickFilter g;
    g.begin(500.0f);
    feedMadgwick(g, 250, 0.002f, 0.0f, 60.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    CHECK_NEAR(g.getPitch(), 30.0f, 0.05f);
    CHECK_NEAR(g.getRoll(), 0.0f, 0.05f);
    CHECK_NEAR(quatNorm(g), 1.0f, 1e-4f);
}

TEST_CASE(madgwick_delta_time_controls_integration) {
    MadgwickFilter f1;
    MadgwickFilter f2;
    f1.begin(1000.0f);
    f2.begin(500.0f);

    // 60 deg/s for 0.5 s = 30 deg through different dt / step combinations.
    feedMadgwick(f1, 500, 0.001f, 0.0f, 0.0f, 60.0f, 0.0f, 0.0f, 0.0f);
    feedMadgwick(f2, 250, 0.002f, 0.0f, 0.0f, 60.0f, 0.0f, 0.0f, 0.0f);

    CHECK_NEAR(f1.getYaw(), 30.0f, 0.05f);
    CHECK_NEAR(f2.getYaw(), 30.0f, 0.05f);
    CHECK_NEAR(f1.getYaw(), f2.getYaw(), 1e-2f);
}

TEST_CASE(madgwick_gravity_from_quaternion_matches_angle_formula) {
    MadgwickFilter f;
    // Arbitrary unit quaternion (normalize 0.8, 0.2, -0.3, 0.4).
    const float n = sqrtf(0.8f * 0.8f + 0.2f * 0.2f + 0.3f * 0.3f + 0.4f * 0.4f);
    f.q0 = 0.8f / n;
    f.q1 = 0.2f / n;
    f.q2 = -0.3f / n;
    f.q3 = 0.4f / n;

    float gx, gy, gz;
    f.getGravity(&gx, &gy, &gz);

    float agx, agy, agz;
    state_estimator::gravityFromAngles(f.getPitch(), f.getRoll(), agx, agy, agz);
    const float G = state_estimator::G;

    CHECK_NEAR(agx / G, gx, 1e-4f);
    CHECK_NEAR(agy / G, gy, 1e-4f);
    CHECK_NEAR(agz / G, gz, 1e-4f);
}

TEST_CASE(madgwick_quaternion_stays_normalized_under_large_rates) {
    MadgwickFilter f;
    f.begin(200.0f);

    for (int i = 0; i < 500; i++) {
        f.setDeltaTime(0.005f);
        f.updateIMU(500.0f, -300.0f, 800.0f, 0.1f, -0.2f, 0.95f);
        CHECK_NEAR(quatNorm(f), 1.0f, 1e-3f);
    }
}

TEST_CASE(madgwick_pitch_clamps_at_gimbal) {
    MadgwickFilter f;

    f.q0 = 1.0f; f.q1 = 0.0f; f.q2 = 1.0f; f.q3 = 0.0f;  // sinp = 2 > 1
    CHECK_NEAR(f.getPitch(), 90.0f, 1e-4f);

    f.q0 = 1.0f; f.q1 = 0.0f; f.q2 = -1.0f; f.q3 = 0.0f;  // sinp = -2 < -1
    CHECK_NEAR(f.getPitch(), -90.0f, 1e-4f);
}
