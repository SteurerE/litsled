//! LED pattern logic: brake-light/idle blinking, rainbow hue progression and
//! FastLED-compatible rainbow HSV -> RGB conversion.
//! Ported from `src/logic/led_patterns.h`.

use crate::brake::BrakeState;

// 2 sections x 9 LEDs = 18 LEDs total
// Physical wiring order: [BRAKE LIGHT] -> [RAINBOW]
pub const NUM_LEDS: usize = 18;

pub const SECTION_BRAKE_START: u8 = 0;
pub const SECTION_BRAKE_END: u8 = 8;
pub const SECTION_BRAKE_COUNT: u8 = SECTION_BRAKE_END - SECTION_BRAKE_START + 1;

pub const SECTION_RAINBOW_START: u8 = 9;
pub const SECTION_RAINBOW_END: u8 = 17;
pub const SECTION_RAINBOW_COUNT: u8 = SECTION_RAINBOW_END - SECTION_RAINBOW_START + 1;

pub const FULL_BRIGHTNESS: u8 = 255;

// Idle brake-light pattern (not braking)
pub const BRAKE_BASE_BRIGHTNESS: u8 = 45;
pub const BRAKE_BLINK_BRIGHTNESS: u8 = 75;
pub const BLINK_PERIOD_MS: u16 = 700;
pub const BLINK_ON_TIME_MS: u16 = 250;

// Rainbow animation configuration
pub const RAINBOW_MIN_SPEED: f32 = 3.0;
pub const RAINBOW_MAX_SPEED: f32 = 15.0;
pub const RAINBOW_PITCH_SCALE: f32 = 0.60;
pub const RAINBOW_HUE_DELTA: u8 = 28;
pub const RAINBOW_BRIGHTNESS: u8 = 255;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rgb8 {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb8 {
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LedFrame {
    pub leds: [Rgb8; NUM_LEDS],
}

impl Default for LedFrame {
    fn default() -> Self {
        Self {
            leds: [Rgb8::default(); NUM_LEDS],
        }
    }
}

/// Solid brake light applies during Braking and Releasing (debounce), not Pending.
pub fn brake_light_on(state: BrakeState) -> bool {
    matches!(state, BrakeState::Braking | BrakeState::Releasing)
}

/// Idle pattern blink phase: on during first 250 ms of each 700 ms period.
pub fn idle_blink_on(now_ms: u32) -> bool {
    (now_ms % BLINK_PERIOD_MS as u32) < BLINK_ON_TIME_MS as u32
}

/// Idle brake LED: even LEDs constant base brightness, odd LEDs blink.
pub fn idle_brake_led(index: u8, now_ms: u32) -> Rgb8 {
    if (index - SECTION_BRAKE_START) % 2 == 0 {
        Rgb8::new(BRAKE_BASE_BRIGHTNESS, 0, 0)
    } else {
        let brightness = if idle_blink_on(now_ms) {
            BRAKE_BLINK_BRIGHTNESS
        } else {
            BRAKE_BASE_BRIGHTNESS
        };
        Rgb8::new(brightness, 0, 0)
    }
}

/// Advance the rainbow hue offset using the current pitch (deg).
pub fn update_rainbow_hue(hue_offset: &mut u16, pitch_deg: f32) {
    let mut speed = RAINBOW_MIN_SPEED + (pitch_deg * RAINBOW_PITCH_SCALE);
    if speed > RAINBOW_MAX_SPEED {
        speed = RAINBOW_MAX_SPEED;
    }
    if speed < -RAINBOW_MAX_SPEED {
        speed = -RAINBOW_MAX_SPEED;
    }

    let delta = (speed * 10.0) as i16;
    *hue_offset = hue_offset.wrapping_add(delta as u16);
}

/// FastLED scale8() with FASTLED_SCALE8_FIXED=1: ((u16)i * (1 + scale)) >> 8
pub fn scale8(i: u8, scale: u8) -> u8 {
    (((i as u16) * (1 + scale as u16)) >> 8) as u8
}

/// Port of FastLED's hsv2rgb_rainbow() for sat=255, val=255.
pub fn hue_to_rgb_rainbow(hue: u8) -> Rgb8 {
    let offset = hue & 0x1F; // 0..31
    let offset8 = offset << 3; // 0..248
    let third = scale8(offset8, (256u16 / 3) as u8); // 85
    let twothirds = scale8(offset8, (256u16 * 2 / 3) as u8); // 170

    let (r, g, b) = match hue >> 5 {
        0 => (255 - third, third, 0),
        1 => (171, 85 + third, 0),
        2 => (171 - twothirds, 170 + third, 0),
        3 => (0, 255 - third, third),
        4 => (0, 171 - twothirds, 85 + twothirds),
        5 => (third, 0, 255 - third),
        6 => (85 + third, 0, 171 - third),
        _ => (170 + third, 0, 85 - third),
    };
    Rgb8::new(r, g, b)
}

pub fn rainbow_led_color(hue_offset: u16, rainbow_index: u8) -> Rgb8 {
    let base_hue = (hue_offset / 10) as u8;
    let hue = base_hue.wrapping_add(rainbow_index * RAINBOW_HUE_DELTA);
    hue_to_rgb_rainbow(hue)
}

/// Build the full 18-LED frame for the current brake state, time and hue offset.
pub fn compute_led_frame(frame: &mut LedFrame, state: BrakeState, now_ms: u32, hue_offset: u16) {
    let brake_on = brake_light_on(state);
    for i in SECTION_BRAKE_START..=SECTION_BRAKE_END {
        frame.leds[i as usize] = if brake_on {
            Rgb8::new(FULL_BRIGHTNESS, 0, 0)
        } else {
            idle_brake_led(i, now_ms)
        };
    }

    for i in SECTION_RAINBOW_START..=SECTION_RAINBOW_END {
        frame.leds[i as usize] =
            rainbow_led_color(hue_offset, (i - SECTION_RAINBOW_START) as u8);
    }
}
