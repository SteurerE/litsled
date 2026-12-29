#pragma once

// Hardware-independent LED pattern logic: brake-light/idle blinking, rainbow
// hue progression and FastLED-compatible rainbow HSV -> RGB conversion.

#include <stdint.h>

#include "brake_detector.h"

struct Rgb8 {
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

namespace led_patterns {

// 2 sections x 9 LEDs = 18 LEDs total
// Physical wiring order: [BRAKE LIGHT] -> [RAINBOW]
constexpr uint8_t NUM_LEDS = 18;

constexpr uint8_t SECTION_BRAKE_START = 0;
constexpr uint8_t SECTION_BRAKE_END = 8;
constexpr uint8_t SECTION_BRAKE_COUNT = SECTION_BRAKE_END - SECTION_BRAKE_START + 1;

constexpr uint8_t SECTION_RAINBOW_START = 9;
constexpr uint8_t SECTION_RAINBOW_END = 17;
constexpr uint8_t SECTION_RAINBOW_COUNT = SECTION_RAINBOW_END - SECTION_RAINBOW_START + 1;

constexpr uint8_t FULL_BRIGHTNESS = 255;

// Idle brake-light pattern (not braking)
constexpr uint8_t BRAKE_BASE_BRIGHTNESS = 45;      // Always-on base brightness
constexpr uint8_t BRAKE_BLINK_BRIGHTNESS = 75;     // Subtle blink
constexpr uint16_t BLINK_PERIOD_MS = 700;          // Blink cycle (700ms = ~1.4Hz)
constexpr uint16_t BLINK_ON_TIME_MS = 250;         // How long the blink stays bright

// Rainbow animation configuration (tuned for ski slopes: 5-40 deg typical)
constexpr float RAINBOW_MIN_SPEED = 3.0f;     // Minimum hue change per update
constexpr float RAINBOW_MAX_SPEED = 15.0f;    // Maximum hue change per update
constexpr float RAINBOW_PITCH_SCALE = 0.60f;  // How much pitch affects speed (max at 20 deg)
constexpr uint8_t RAINBOW_HUE_DELTA = 28;     // Hue difference between adjacent LEDs
constexpr uint8_t RAINBOW_BRIGHTNESS = 255;

struct LedFrame {
    Rgb8 leds[NUM_LEDS];
};

// Solid brake light applies during BRAKING and RELEASING (debounce), not PENDING.
inline bool brakeLightOn(BrakeState state) {
    return (state == BrakeState::BRAKING) || (state == BrakeState::RELEASING);
}

// Idle pattern: even LEDs constant base brightness, odd LEDs blink.
inline bool idleBlinkOn(uint32_t nowMs) {
    return (nowMs % BLINK_PERIOD_MS) < BLINK_ON_TIME_MS;
}

inline Rgb8 idleBrakeLed(uint8_t index, uint32_t nowMs) {
    if (((index - SECTION_BRAKE_START) % 2) == 0) {
        return {BRAKE_BASE_BRIGHTNESS, 0, 0};
    }
    const uint8_t brightness = idleBlinkOn(nowMs) ? BRAKE_BLINK_BRIGHTNESS : BRAKE_BASE_BRIGHTNESS;
    return {brightness, 0, 0};
}

// Advance the rainbow hue offset using the current pitch (deg).
inline void updateRainbowHue(uint16_t& hueOffset, float pitchDeg) {
    float speed = RAINBOW_MIN_SPEED + (pitchDeg * RAINBOW_PITCH_SCALE);
    if (speed > RAINBOW_MAX_SPEED) speed = RAINBOW_MAX_SPEED;
    if (speed < -RAINBOW_MAX_SPEED) speed = -RAINBOW_MAX_SPEED;

    const int16_t delta = (int16_t)(speed * 10.0f);
    const int32_t sum = (int32_t)hueOffset + (int32_t)delta;
    hueOffset = (uint16_t)sum;  // wraps modulo 65536, matching uint16_t += int16_t
}

// FastLED scale8() with FASTLED_SCALE8_FIXED=1: ((u16)i * (1 + scale)) >> 8
inline uint8_t scale8(uint8_t i, uint8_t scale) {
    return (uint8_t)(((uint16_t)i * (uint16_t)(1 + scale)) >> 8);
}

// Port of FastLED's hsv2rgb_rainbow() for sat=255, val=255 (the only
// combination used by the firmware: CHSV(hue, 255, 255)).
inline Rgb8 hueToRgbRainbow(uint8_t hue) {
    const uint8_t offset = hue & 0x1F;       // 0..31
    const uint8_t offset8 = (uint8_t)(offset << 3);  // 0..248
    const uint8_t third = scale8(offset8, (uint8_t)(256 / 3));        // 85
    const uint8_t twothirds = scale8(offset8, (uint8_t)((256 * 2) / 3));  // 170

    uint8_t r, g, b;
    const uint8_t section = (uint8_t)(hue >> 5);  // 0..7
    switch (section) {
        case 0:  // R -> O
            r = (uint8_t)(255 - third); g = third; b = 0;
            break;
        case 1:  // O -> Y (Y1 boost: r fixed at 171)
            r = 171; g = (uint8_t)(85 + third); b = 0;
            break;
        case 2:  // Y -> G
            r = (uint8_t)(171 - twothirds); g = (uint8_t)(170 + third); b = 0;
            break;
        case 3:  // G -> A
            r = 0; g = (uint8_t)(255 - third); b = third;
            break;
        case 4:  // A -> B
            r = 0; g = (uint8_t)(171 - twothirds); b = (uint8_t)(85 + twothirds);
            break;
        case 5:  // B -> P
            r = third; g = 0; b = (uint8_t)(255 - third);
            break;
        case 6:  // P -> K
            r = (uint8_t)(85 + third); g = 0; b = (uint8_t)(171 - third);
            break;
        default:  // 7: K -> R
            r = (uint8_t)(170 + third); g = 0; b = (uint8_t)(85 - third);
            break;
    }
    return {r, g, b};
}

inline Rgb8 rainbowLedColor(uint16_t hueOffset, uint8_t rainbowIndex) {
    const uint8_t baseHue = (uint8_t)(hueOffset / 10);
    const uint8_t hue = (uint8_t)(baseHue + rainbowIndex * RAINBOW_HUE_DELTA);
    return hueToRgbRainbow(hue);
}

// Build the full 18-LED frame for the current brake state, time and hue offset.
inline void computeLedFrame(LedFrame& frame, BrakeState state, uint32_t nowMs, uint16_t hueOffset) {
    const bool brakeOn = brakeLightOn(state);
    for (uint8_t i = SECTION_BRAKE_START; i <= SECTION_BRAKE_END; i++) {
        if (brakeOn) {
            frame.leds[i] = {FULL_BRIGHTNESS, 0, 0};
        } else {
            frame.leds[i] = idleBrakeLed(i, nowMs);
        }
    }

    for (uint8_t i = SECTION_RAINBOW_START; i <= SECTION_RAINBOW_END; i++) {
        frame.leds[i] = rainbowLedColor(hueOffset, (uint8_t)(i - SECTION_RAINBOW_START));
    }
}

}  // namespace led_patterns
