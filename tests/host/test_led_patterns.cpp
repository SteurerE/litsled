#include <stdint.h>

#include "logic/led_patterns.h"
#include "test_framework.h"

namespace {

void checkRgb(const Rgb8& c, uint8_t r, uint8_t g, uint8_t b) {
    CHECK_EQ((int)c.r, (int)r);
    CHECK_EQ((int)c.g, (int)g);
    CHECK_EQ((int)c.b, (int)b);
}

}  // namespace

TEST_CASE(led_brake_light_active_only_in_braking_and_releasing) {
    CHECK(!led_patterns::brakeLightOn(BrakeState::IDLE));
    CHECK(!led_patterns::brakeLightOn(BrakeState::PENDING));
    CHECK(led_patterns::brakeLightOn(BrakeState::BRAKING));
    CHECK(led_patterns::brakeLightOn(BrakeState::RELEASING));
}

TEST_CASE(led_idle_blink_timing_and_brightness) {
    CHECK(led_patterns::idleBlinkOn(0));
    CHECK(led_patterns::idleBlinkOn(249));
    CHECK(!led_patterns::idleBlinkOn(250));
    CHECK(!led_patterns::idleBlinkOn(699));
    CHECK(led_patterns::idleBlinkOn(700));
    CHECK(led_patterns::idleBlinkOn(949));
    CHECK(!led_patterns::idleBlinkOn(950));

    // Even LEDs (0,2,4,6,8) are constant base brightness 45.
    checkRgb(led_patterns::idleBrakeLed(0, 0), 45, 0, 0);
    checkRgb(led_patterns::idleBrakeLed(2, 0), 45, 0, 0);
    checkRgb(led_patterns::idleBrakeLed(8, 0), 45, 0, 0);

    // Odd LEDs (1,3,5,7) blink 75 during first 250 ms of each 700 ms period.
    checkRgb(led_patterns::idleBrakeLed(1, 0), 75, 0, 0);
    checkRgb(led_patterns::idleBrakeLed(3, 249), 75, 0, 0);
    checkRgb(led_patterns::idleBrakeLed(5, 250), 45, 0, 0);
    checkRgb(led_patterns::idleBrakeLed(7, 699), 45, 0, 0);
    checkRgb(led_patterns::idleBrakeLed(1, 700), 75, 0, 0);
}

TEST_CASE(led_rainbow_hue_speed_matches_pitch_and_clamps) {
    uint16_t offset = 0;

    led_patterns::updateRainbowHue(offset, 0.0f);   // speed 3 -> +30
    CHECK_EQ(offset, 30);

    offset = 0;
    led_patterns::updateRainbowHue(offset, 20.0f);  // speed 15 -> +150 (clamp at 20 deg)
    CHECK_EQ(offset, 150);

    offset = 0;
    led_patterns::updateRainbowHue(offset, 40.0f);  // 27 -> clamped 15 -> +150
    CHECK_EQ(offset, 150);

    offset = 0;
    led_patterns::updateRainbowHue(offset, -10.0f);  // speed -3 -> -30 -> wraps
    CHECK_EQ(offset, (uint16_t)(65536 - 30));

    offset = 0;
    led_patterns::updateRainbowHue(offset, -100.0f);  // -57 -> clamped -15 -> -150
    CHECK_EQ(offset, (uint16_t)(65536 - 150));

    // Truncation toward zero of (speed * 10).
    offset = 0;
    led_patterns::updateRainbowHue(offset, 1.25f);  // speed 3.75 -> 37.5 -> 37
    CHECK_EQ(offset, 37);

    offset = 0;
    led_patterns::updateRainbowHue(offset, -1.25f);  // speed 2.25 -> 22.5 -> 22
    CHECK_EQ(offset, 22);

    // uint16_t wrap-around in both directions.
    offset = 65500;
    led_patterns::updateRainbowHue(offset, 40.0f);  // +150
    CHECK_EQ(offset, 114);

    offset = 50;
    led_patterns::updateRainbowHue(offset, -100.0f);  // -150
    CHECK_EQ(offset, (uint16_t)(50 - 150 + 65536));
}

TEST_CASE(led_rainbow_color_matches_fastled_rainbow_wheel) {
    checkRgb(led_patterns::hueToRgbRainbow(0), 255, 0, 0);
    checkRgb(led_patterns::hueToRgbRainbow(32), 171, 85, 0);
    checkRgb(led_patterns::hueToRgbRainbow(64), 171, 170, 0);
    checkRgb(led_patterns::hueToRgbRainbow(85), 59, 226, 0);
    checkRgb(led_patterns::hueToRgbRainbow(96), 0, 255, 0);
    checkRgb(led_patterns::hueToRgbRainbow(128), 0, 171, 85);
    checkRgb(led_patterns::hueToRgbRainbow(160), 0, 0, 255);
    checkRgb(led_patterns::hueToRgbRainbow(170), 26, 0, 229);
    checkRgb(led_patterns::hueToRgbRainbow(192), 85, 0, 171);
    checkRgb(led_patterns::hueToRgbRainbow(224), 170, 0, 85);
    checkRgb(led_patterns::hueToRgbRainbow(255), 253, 0, 2);
}

TEST_CASE(led_rainbow_led_hue_steps_by_28_and_base_hue_wraps) {
    for (uint8_t k = 0; k < led_patterns::SECTION_RAINBOW_COUNT; k++) {
        const Rgb8 actual = led_patterns::rainbowLedColor(0, k);
        const Rgb8 expected = led_patterns::hueToRgbRainbow((uint8_t)(k * 28));
        checkRgb(actual, expected.r, expected.g, expected.b);
    }

    // base hue = (uint8_t)(hueOffset / 10): 65535 / 10 = 6553 -> 153 mod 256
    const uint16_t offset = 65535;
    for (uint8_t k = 0; k < led_patterns::SECTION_RAINBOW_COUNT; k++) {
        const uint8_t hue = (uint8_t)((uint16_t)(offset / 10) + k * 28);
        const Rgb8 actual = led_patterns::rainbowLedColor(offset, k);
        const Rgb8 expected = led_patterns::hueToRgbRainbow(hue);
        checkRgb(actual, expected.r, expected.g, expected.b);
    }
}

TEST_CASE(led_frame_brake_section_follows_state) {
    led_patterns::LedFrame frame{};

    // PENDING shows the idle pattern (brake light must NOT be on yet).
    led_patterns::computeLedFrame(frame, BrakeState::PENDING, 0, 0);
    checkRgb(frame.leds[0], 45, 0, 0);
    checkRgb(frame.leds[1], 75, 0, 0);  // blink on at t=0
    checkRgb(frame.leds[8], 45, 0, 0);
    checkRgb(frame.leds[9], 255, 0, 0);  // rainbow starts at hue 0
    const Rgb8 lastRainbow = led_patterns::hueToRgbRainbow(8 * 28);
    checkRgb(frame.leds[17], lastRainbow.r, lastRainbow.g, lastRainbow.b);

    // IDLE after blink on-time -> odd LED at base brightness.
    led_patterns::computeLedFrame(frame, BrakeState::IDLE, 300, 0);
    checkRgb(frame.leds[0], 45, 0, 0);
    checkRgb(frame.leds[1], 45, 0, 0);
    checkRgb(frame.leds[7], 45, 0, 0);

    // BRAKING and RELEASING: solid red (255,0,0) on all 9 brake LEDs.
    const BrakeState solidStates[] = {BrakeState::BRAKING, BrakeState::RELEASING};
    for (BrakeState state : solidStates) {
        led_patterns::computeLedFrame(frame, state, 300, 0);
        for (uint8_t i = led_patterns::SECTION_BRAKE_START;
             i <= led_patterns::SECTION_BRAKE_END; i++) {
            checkRgb(frame.leds[i], 255, 0, 0);
        }
    }

    // Rainbow section uses current hue offset for all states.
    led_patterns::computeLedFrame(frame, BrakeState::IDLE, 20, 1234);
    const uint8_t baseHue = (uint8_t)(1234 / 10);
    for (uint8_t k = 0; k < led_patterns::SECTION_RAINBOW_COUNT; k++) {
        const Rgb8 expected = led_patterns::hueToRgbRainbow((uint8_t)(baseHue + k * 28));
        checkRgb(frame.leds[led_patterns::SECTION_RAINBOW_START + k], expected.r, expected.g,
                 expected.b);
    }
}
