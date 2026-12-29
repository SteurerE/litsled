// Replays the shared golden CSV fixtures (also used by the Rust port tests).

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "logic/brake_detector.h"
#include "logic/led_patterns.h"
#include "logic/madgwick.h"
#include "logic/state_estimator.h"
#include "test_framework.h"

#ifndef FIXTURE_DIR
#define FIXTURE_DIR "tests/fixtures"
#endif

namespace {

std::vector<std::vector<std::string>> readCsv(const std::string& name) {
    std::ifstream file(std::string(FIXTURE_DIR) + "/" + name);
    std::vector<std::vector<std::string>> rows;
    std::string line;
    CHECK(file.good());
    if (!std::getline(file, line)) return rows;  // skip header
    while (std::getline(file, line)) {
        if (line.empty()) continue;
        std::vector<std::string> cols;
        std::stringstream ss(line);
        std::string col;
        while (std::getline(ss, col, ',')) cols.push_back(col);
        rows.push_back(cols);
    }
    return rows;
}

float toF(const std::string& s) { return strtof(s.c_str(), nullptr); }
int toI(const std::string& s) { return (int)strtol(s.c_str(), nullptr, 10); }

std::string rgbToString(const Rgb8& c) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%u:%u:%u", (unsigned)c.r, (unsigned)c.g, (unsigned)c.b);
    return std::string(buf);
}

}  // namespace

TEST_CASE(fixture_madgwick_vectors_replay) {
    const auto rows = readCsv("madgwick_vectors.csv");
    CHECK_EQ(rows.size(), (size_t)400);

    MadgwickFilter f;
    f.begin(500.0f);

    for (size_t i = 0; i < rows.size(); i++) {
        const auto& c = rows[i];
        CHECK_EQ(c.size(), (size_t)18);
        if (c.size() < 18) return;
        CHECK_EQ(toI(c[0]), (int)i);

        const float dt = toF(c[1]);
        const float gx = toF(c[2]), gy = toF(c[3]), gz = toF(c[4]);
        const float ax = toF(c[5]), ay = toF(c[6]), az = toF(c[7]);

        f.setDeltaTime(dt);
        f.updateIMU(gx, gy, gz, ax, ay, az);

        CHECK(f.q0 == f.q0);  // no NaN
        CHECK_NEAR(f.q0, toF(c[8]), 1e-4f);
        CHECK_NEAR(f.q1, toF(c[9]), 1e-4f);
        CHECK_NEAR(f.q2, toF(c[10]), 1e-4f);
        CHECK_NEAR(f.q3, toF(c[11]), 1e-4f);
        CHECK_NEAR(f.getRoll(), toF(c[12]), 1e-3f);
        CHECK_NEAR(f.getPitch(), toF(c[13]), 1e-3f);
        CHECK_NEAR(f.getYaw(), toF(c[14]), 1e-3f);

        float gravX, gravY, gravZ;
        f.getGravity(&gravX, &gravY, &gravZ);
        CHECK_NEAR(gravX, toF(c[15]), 1e-3f);
        CHECK_NEAR(gravY, toF(c[16]), 1e-3f);
        CHECK_NEAR(gravZ, toF(c[17]), 1e-3f);
    }
}

TEST_CASE(fixture_control_loop_trace_replay) {
    const auto rows = readCsv("control_loop_trace.csv");
    CHECK_EQ(rows.size(), (size_t)4000);

    state_estimator::StateEstimator estimator;
    estimator.begin(500.0f);
    BrakeDetector detector;
    uint16_t hueOffset = 0;
    uint32_t lastLedUpdate = 0;
    led_patterns::LedFrame frame{};

    std::vector<std::pair<uint32_t, int>> transitions;
    int prevState = (int)BrakeState::IDLE;

    for (size_t i = 0; i < rows.size(); i++) {
        const auto& c = rows[i];
        CHECK_EQ(c.size(), (size_t)20);
        if (c.size() < 20) return;

        const uint32_t tMs = (uint32_t)toI(c[1]);
        CHECK_EQ(toI(c[0]), (int)i);
        CHECK_EQ((uint32_t)toI(c[1]), (uint32_t)i * 2u);

        state_estimator::ImuSample sample;
        sample.ax = (int16_t)toI(c[2]);
        sample.ay = (int16_t)toI(c[3]);
        sample.az = (int16_t)toI(c[4]);
        sample.gx = (int16_t)toI(c[5]);
        sample.gy = (int16_t)toI(c[6]);
        sample.gz = (int16_t)toI(c[7]);

        estimator.setDeltaTime(0.002f);
        const state_estimator::AttitudeSample out = estimator.update(sample);
        detector.update(out.brakeAccelX, out.forwardSpeed, tMs);

        if (tMs - lastLedUpdate >= 20) {
            lastLedUpdate = tMs;
            led_patterns::updateRainbowHue(hueOffset, out.pitch);
            led_patterns::computeLedFrame(frame, detector.state, tMs, hueOffset);
        }

        CHECK(isfinite(out.roll));
        CHECK(isfinite(out.pitch));
        CHECK(isfinite(out.accelX));
        CHECK(isfinite(detector.accelForwardFiltered));

        CHECK_NEAR(out.roll, toF(c[8]), 1e-4f);
        CHECK_NEAR(out.pitch, toF(c[9]), 1e-4f);
        CHECK_NEAR(out.accelX, toF(c[10]), 1e-4f);
        CHECK_NEAR(detector.accelForwardFiltered, toF(c[11]), 1e-4f);
        CHECK_EQ((int)detector.state, toI(c[12]));
        CHECK_EQ(detector.isBraking, toI(c[13]) != 0);
        CHECK_EQ(detector.brakePending, toI(c[14]) != 0);
        CHECK_EQ((unsigned)hueOffset, (unsigned)(uint32_t)toI(c[15]));

        CHECK_STR_EQ(rgbToString(frame.leds[0]), c[16]);
        CHECK_STR_EQ(rgbToString(frame.leds[1]), c[17]);
        CHECK_STR_EQ(rgbToString(frame.leds[9]), c[18]);
        CHECK_STR_EQ(rgbToString(frame.leds[17]), c[19]);

        if ((int)detector.state != prevState) {
            transitions.push_back({tMs, (int)detector.state});
            prevState = (int)detector.state;
        }
    }

    // Golden state timeline: brake confirmed 50 ms after threshold crossing,
    // light held for 1000 ms, release debounced for 50 ms.
    const std::vector<std::pair<uint32_t, int>> expectedTransitions = {
        {1008, (int)BrakeState::PENDING},  {1058, (int)BrakeState::BRAKING},
        {2058, (int)BrakeState::RELEASING}, {2108, (int)BrakeState::IDLE},
        {3108, (int)BrakeState::PENDING}, {3158, (int)BrakeState::BRAKING},
        {4158, (int)BrakeState::RELEASING}, {4208, (int)BrakeState::IDLE},
    };
    CHECK_EQ(transitions.size(), expectedTransitions.size());
    for (size_t i = 0; i < transitions.size() && i < expectedTransitions.size(); i++) {
        CHECK_EQ(transitions[i].first, expectedTransitions[i].first);
        CHECK_EQ(transitions[i].second, expectedTransitions[i].second);
    }

    // Spot-check representative LED frames (row index = t_ms / 2).
    const auto rowAt = [&](uint32_t tMs) -> const std::vector<std::string>& {
        return rows[tMs / 2];
    };
    // t=100: IDLE, blink on -> even 45, odd 75.
    CHECK_EQ(toI(rowAt(100)[12]), (int)BrakeState::IDLE);
    CHECK_STR_EQ(rowAt(100)[16], "45:0:0");
    CHECK_STR_EQ(rowAt(100)[17], "75:0:0");
    // t=300: IDLE, blink off -> odd also 45.
    CHECK_STR_EQ(rowAt(300)[16], "45:0:0");
    CHECK_STR_EQ(rowAt(300)[17], "45:0:0");
    // t=1020: PENDING -> brake light still idle pattern (not full red).
    CHECK_EQ(toI(rowAt(1020)[12]), (int)BrakeState::PENDING);
    CHECK_STR_EQ(rowAt(1020)[16], "45:0:0");
    CHECK_STR_EQ(rowAt(1020)[17], "45:0:0");
    // t=1100: BRAKING -> solid red.
    CHECK_EQ(toI(rowAt(1100)[12]), (int)BrakeState::BRAKING);
    CHECK_STR_EQ(rowAt(1100)[16], "255:0:0");
    CHECK_STR_EQ(rowAt(1100)[17], "255:0:0");
    // t=2120: IDLE between brake events, blink on (2120 % 700 = 20 < 250).
    CHECK_EQ(toI(rowAt(2120)[12]), (int)BrakeState::IDLE);
    CHECK_STR_EQ(rowAt(2120)[16], "45:0:0");
    CHECK_STR_EQ(rowAt(2120)[17], "75:0:0");
    // t=2400: still IDLE but blink off (2400 % 700 = 300 >= 250).
    CHECK_STR_EQ(rowAt(2400)[17], "45:0:0");
}
