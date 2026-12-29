// Golden fixture generator for shared C++ / Rust characterization tests.
//
// Usage:
//   clang++ -std=c++17 -O2 -I src tests/tools/generate_fixtures.cpp -o /tmp/gen
//   /tmp/gen tests/fixtures
//
// Writes:
//   tests/fixtures/madgwick_vectors.csv
//   tests/fixtures/control_loop_trace.csv
//
// Inputs and expected values are printed with %.9g, which round-trips f32
// exactly, so the Rust tests read the same float values the C++ code used.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <string>

#include "logic/brake_detector.h"
#include "logic/led_patterns.h"
#include "logic/madgwick.h"
#include "logic/state_estimator.h"

namespace {

constexpr float PI = 3.14159265358979323846f;
float degToRad(float deg) { return deg * PI / 180.0f; }

void generateMadgwickVectors(const std::string& path) {
    FILE* f = fopen(path.c_str(), "w");
    if (!f) {
        perror(path.c_str());
        exit(1);
    }
    fprintf(f,
            "step,dt,gx,gy,gz,ax,ay,az,exp_q0,exp_q1,exp_q2,exp_q3,exp_roll,exp_pitch,exp_yaw,"
            "exp_grav_x,exp_grav_y,exp_grav_z\n");

    MadgwickFilter filter;
    filter.begin(500.0f);

    const float pitchDeg = 15.0f;
    const float rollDeg = -10.0f;
    const float tiltAx = -sinf(degToRad(pitchDeg));
    const float tiltAy = sinf(degToRad(rollDeg)) * cosf(degToRad(pitchDeg));
    const float tiltAz = cosf(degToRad(rollDeg)) * cosf(degToRad(pitchDeg));

    for (int step = 0; step < 400; step++) {
        float dt = 0.002f;
        float gx = 0.0f, gy = 0.0f, gz = 0.0f;
        float ax = 0.0f, ay = 0.0f, az = 1.0f;

        if (step < 100) {
            // Stationary flat: identity orientation, zero gradient (NaN guard).
            ax = 0.0f; ay = 0.0f; az = 1.0f;
        } else if (step < 200) {
            // Gyro-only integration (zero accel skips feedback).
            gx = 10.0f; gy = -5.0f; gz = 20.0f;
            ax = 0.0f; ay = 0.0f; az = 0.0f;
        } else if (step < 300) {
            // Stationary tilt (pitch +15, roll -10): accelerometer feedback.
            ax = tiltAx; ay = tiltAy; az = tiltAz;
        } else {
            // Dynamic motion: rotation while near flat with small linear accel.
            gx = 5.0f; gy = -10.0f; gz = 30.0f;
            ax = 0.05f; ay = -0.1f; az = 0.99f;
        }

        filter.setDeltaTime(dt);
        filter.updateIMU(gx, gy, gz, ax, ay, az);

        float gravX, gravY, gravZ;
        filter.getGravity(&gravX, &gravY, &gravZ);

        fprintf(f,
                "%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
                "%.9g,%.9g,%.9g\n",
                step, dt, gx, gy, gz, ax, ay, az, filter.q0, filter.q1, filter.q2, filter.q3,
                filter.getRoll(), filter.getPitch(), filter.getYaw(), gravX, gravY, gravZ);
    }
    fclose(f);
}

const char* stateName(BrakeState state) {
    switch (state) {
        case BrakeState::IDLE: return "IDLE";
        case BrakeState::PENDING: return "PENDING";
        case BrakeState::BRAKING: return "BRAKING";
        case BrakeState::RELEASING: return "RELEASING";
    }
    return "?";
}

void generateControlLoopTrace(const std::string& path) {
    FILE* f = fopen(path.c_str(), "w");
    if (!f) {
        perror(path.c_str());
        exit(1);
    }
    fprintf(f,
            "tick,t_ms,ax,ay,az,gx,gy,gz,exp_roll,exp_pitch,exp_accel_x,exp_filtered_x,"
            "exp_state,exp_is_braking,exp_pending,exp_hue_offset,exp_led0,exp_led1,exp_led9,"
            "exp_led17\n");

    state_estimator::StateEstimator estimator;
    estimator.begin(500.0f);
    BrakeDetector detector;
    uint16_t hueOffset = 0;
    uint32_t lastLedUpdate = 0;
    led_patterns::LedFrame frame{};

    const int totalTicks = 4000;  // 8000 ms at 500 Hz
    int lastLoggedState = -1;

    for (int tick = 0; tick < totalTicks; tick++) {
        const uint32_t t = (uint32_t)tick * 2u;  // ms

        float accelLinearX = 0.0f;  // m/s^2 along X, flat orientation baseline
        float pitchDeg = 0.0f;
        float pitchRateDps = 0.0f;

        if (t >= 300 && t < 600) {
            // Forward push-off: arms brake detection.
            accelLinearX = 2.5f;
        } else if (t >= 1000 && t < 1700) {
            // Sustained deceleration: -3 m/s^2 forward acceleration.
            accelLinearX = -3.0f;
        } else if (t >= 2400 && t < 2700) {
            // Second forward push-off (re-arm after the first brake sequence).
            accelLinearX = 2.5f;
        } else if (t >= 3100 && t < 3600) {
            // Short braking event (release before hold time expires).
            accelLinearX = -3.0f;
        } else if (t >= 4000 && t < 5000) {
            // Rotate from 0 to +20 deg pitch at 20 deg/s.
            pitchDeg = 20.0f * (float)(t - 4000) / 1000.0f;
            pitchRateDps = 20.0f;
        } else if (t >= 5000 && t < 5800) {
            pitchDeg = 20.0f;
        } else if (t >= 5800 && t < 7300) {
            // Rotate from +20 to -35 deg over 1.5 s.
            const float frac = (float)(t - 5800) / 1500.0f;
            pitchDeg = 20.0f + frac * (-55.0f);
            pitchRateDps = -55.0f / 1.5f;
        } else if (t >= 7300) {
            pitchDeg = -35.0f;
        }

        // Raw sensor readings: gravity projection for the current pitch plus
        // linear acceleration along X (flat baseline for braking phases).
        const float sinPitch = sinf(degToRad(pitchDeg));
        const float cosPitch = cosf(degToRad(pitchDeg));
        const float axG = -sinPitch + (accelLinearX / state_estimator::G);
        const float azG = cosPitch;

        state_estimator::ImuSample sample;
        sample.ax = (int16_t)lroundf(axG * state_estimator::ACCEL_LSB_PER_G);
        sample.ay = 0;
        sample.az = (int16_t)lroundf(azG * state_estimator::ACCEL_LSB_PER_G);
        sample.gx = 0;
        sample.gy = (int16_t)lroundf(pitchRateDps * state_estimator::GYRO_LSB_PER_DPS);
        sample.gz = 0;

        estimator.setDeltaTime(0.002f);
        const state_estimator::AttitudeSample out = estimator.update(sample);
        detector.update(out.brakeAccelX, out.forwardSpeed, t);

        if (t - lastLedUpdate >= 20) {
            lastLedUpdate = t;
            led_patterns::updateRainbowHue(hueOffset, out.pitch);
            led_patterns::computeLedFrame(frame, detector.state, t, hueOffset);
        }

        const Rgb8 l0 = frame.leds[0];
        const Rgb8 l1 = frame.leds[1];
        const Rgb8 l9 = frame.leds[9];
        const Rgb8 l17 = frame.leds[17];

        fprintf(f,
                "%d,%u,%d,%d,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%u,%u:%u:%u,%u:%u:%u,"
                "%u:%u:%u,%u:%u:%u\n",
                tick, t, sample.ax, sample.ay, sample.az, sample.gx, sample.gy, sample.gz,
                out.roll, out.pitch, out.accelX, detector.accelForwardFiltered,
                (int)detector.state, detector.isBraking ? 1 : 0, detector.brakePending ? 1 : 0,
                (unsigned)hueOffset, l0.r, l0.g, l0.b, l1.r, l1.g, l1.b, l9.r, l9.g, l9.b, l17.r,
                l17.g, l17.b);

        if ((int)detector.state != lastLoggedState) {
            fprintf(stderr, "t=%ums state=%s accelX=%.4f pitch=%.3f\n", t,
                    stateName(detector.state), out.accelX, out.pitch);
            lastLoggedState = (int)detector.state;
        }
    }
    fprintf(stderr, "final hueOffset=%u\n", (unsigned)hueOffset);
    fclose(f);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string dir = argc > 1 ? argv[1] : "tests/fixtures";
    generateMadgwickVectors(dir + "/madgwick_vectors.csv");
    generateControlLoopTrace(dir + "/control_loop_trace.csv");
    return 0;
}
