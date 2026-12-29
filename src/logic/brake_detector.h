#pragma once

// Hardware-independent brake detection: median -> EMA -> threshold hysteresis
// -> IDLE/PENDING/BRAKING/RELEASING state machine.
//
// Braking is only armed while the sled moves forward: IDLE -> PENDING needs
// forwardSpeed >= BRAKE_MIN_FORWARD_SPEED_MPS. Once braking is confirmed the
// hold/debounce state machine is latched and no longer depends on speed.

#include <stdint.h>

#include "filters.h"

// Filter settings
constexpr float BRAKE_EMA_ALPHA = 0.15f;  // EMA smoothing factor

// Threshold with hysteresis (in m/s^2)
constexpr float BRAKE_THRESHOLD_ON = -1.0f;   // Trigger braking when accel drops below this
constexpr float BRAKE_THRESHOLD_OFF = -0.5f;  // Release braking when accel rises above this

// Timing requirements
constexpr uint32_t BRAKE_MIN_DURATION_MS = 50;  // Minimum duration to confirm brake
constexpr uint32_t BRAKE_DEBOUNCE_MS = 50;      // Debounce time after release
constexpr uint32_t BRAKE_HOLD_TIME_MS = 1000;   // Minimum time brake light stays on

// Minimum forward speed (m/s) required to arm brake detection.
constexpr float BRAKE_MIN_FORWARD_SPEED_MPS = 0.5f;

enum class BrakeState : uint8_t {
    IDLE,       // No braking, waiting for threshold
    PENDING,    // Threshold crossed, waiting for duration confirmation
    BRAKING,    // Confirmed braking event
    RELEASING   // Brake released, waiting for debounce
};

class BrakeDetector {
public:
    BrakeState state = BrakeState::IDLE;

    MedianFilter medianFilter;
    EmaFilter emaFilter{BRAKE_EMA_ALPHA};

    uint32_t stateEntryTime = 0;
    uint32_t brakeStartTime = 0;  // When braking was confirmed (for hold time)

    float accelForwardFiltered = 0.0f;
    bool isBraking = false;
    bool brakePending = false;

    void update(float rawAccelX, float forwardSpeed, uint32_t nowMs) {
        // Stage 1: filters (median -> EMA)
        const float medianFiltered = medianFilter.update(rawAccelX);
        const float filtered = emaFilter.update(medianFiltered);
        accelForwardFiltered = filtered;

        // Stage 2: threshold checks and forward-motion gate
        const bool belowOnThreshold = (filtered < BRAKE_THRESHOLD_ON);
        const bool aboveOffThreshold = (filtered > BRAKE_THRESHOLD_OFF);
        const bool movingForward = forwardSpeed >= BRAKE_MIN_FORWARD_SPEED_MPS;

        // Stage 3: state machine
        switch (state) {
            case BrakeState::IDLE:
                if (belowOnThreshold && movingForward) {
                    state = BrakeState::PENDING;
                    stateEntryTime = nowMs;
                }
                break;

            case BrakeState::PENDING:
                if (aboveOffThreshold) {
                    // Released before confirmation -> back to IDLE
                    state = BrakeState::IDLE;
                } else if ((uint32_t)(nowMs - stateEntryTime) >= BRAKE_MIN_DURATION_MS) {
                    // Duration met -> confirmed braking
                    state = BrakeState::BRAKING;
                    brakeStartTime = nowMs;
                }
                break;

            case BrakeState::BRAKING:
                // Only allow transition to RELEASING after minimum hold time
                if (aboveOffThreshold && (uint32_t)(nowMs - brakeStartTime) >= BRAKE_HOLD_TIME_MS) {
                    state = BrakeState::RELEASING;
                    stateEntryTime = nowMs;
                }
                break;

            case BrakeState::RELEASING:
                if (belowOnThreshold) {
                    // Re-engaged brake before debounce finished -> back to BRAKING
                    state = BrakeState::BRAKING;
                } else if ((uint32_t)(nowMs - stateEntryTime) >= BRAKE_DEBOUNCE_MS) {
                    // Debounce complete -> back to IDLE
                    state = BrakeState::IDLE;
                }
                break;
        }

        // Stage 4: output flags
        isBraking = (state == BrakeState::BRAKING);
        brakePending = (state == BrakeState::PENDING);
    }

    void reset() {
        state = BrakeState::IDLE;
        medianFilter.reset();
        emaFilter.reset();
        stateEntryTime = 0;
        brakeStartTime = 0;
        accelForwardFiltered = 0.0f;
        isBraking = false;
        brakePending = false;
    }
};
