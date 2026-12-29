#pragma once

// Hardware-independent median and exponential moving average filters used by
// the brake detector.

#include <stdint.h>
#include <string.h>

class MedianFilter {
public:
    static constexpr uint8_t WINDOW = 5;

    float buffer[WINDOW] = {0};
    uint8_t index = 0;

    // Removes spike noise while preserving edges. Buffer is zero-initialized,
    // matching the original startup behavior.
    float update(float newValue) {
        buffer[index] = newValue;
        index = (uint8_t)((index + 1) % WINDOW);

        float sorted[WINDOW];
        memcpy(sorted, buffer, sizeof(sorted));

        for (uint8_t i = 0; i < WINDOW - 1; i++) {
            for (uint8_t j = (uint8_t)(i + 1); j < WINDOW; j++) {
                if (sorted[i] > sorted[j]) {
                    float tmp = sorted[i];
                    sorted[i] = sorted[j];
                    sorted[j] = tmp;
                }
            }
        }
        return sorted[WINDOW / 2];
    }

    void reset() {
        memset(buffer, 0, sizeof(buffer));
        index = 0;
    }
};

class EmaFilter {
public:
    float alpha;
    float value = 0.0f;
    bool initialized = false;

    explicit EmaFilter(float alphaValue) : alpha(alphaValue) {}

    float update(float newValue) {
        if (!initialized) {
            value = newValue;
            initialized = true;
            return newValue;
        }
        value = alpha * newValue + (1.0f - alpha) * value;
        return value;
    }

    void reset() {
        value = 0.0f;
        initialized = false;
    }
};
