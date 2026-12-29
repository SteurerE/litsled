use litsled_core::brake::BrakeState;
use litsled_core::led::*;

fn assert_rgb(c: Rgb8, r: u8, g: u8, b: u8, what: &str) {
    assert_eq!(c, Rgb8::new(r, g, b), "{what}: got {c:?}");
}

#[test]
fn brake_light_active_only_in_braking_and_releasing() {
    assert!(!brake_light_on(BrakeState::Idle));
    assert!(!brake_light_on(BrakeState::Pending));
    assert!(brake_light_on(BrakeState::Braking));
    assert!(brake_light_on(BrakeState::Releasing));
}

#[test]
fn idle_blink_timing_and_brightness() {
    assert!(idle_blink_on(0));
    assert!(idle_blink_on(249));
    assert!(!idle_blink_on(250));
    assert!(!idle_blink_on(699));
    assert!(idle_blink_on(700));
    assert!(idle_blink_on(949));
    assert!(!idle_blink_on(950));

    assert_rgb(idle_brake_led(0, 0), 45, 0, 0, "led0");
    assert_rgb(idle_brake_led(2, 0), 45, 0, 0, "led2");
    assert_rgb(idle_brake_led(8, 0), 45, 0, 0, "led8");

    assert_rgb(idle_brake_led(1, 0), 75, 0, 0, "led1 on");
    assert_rgb(idle_brake_led(3, 249), 75, 0, 0, "led3 on");
    assert_rgb(idle_brake_led(5, 250), 45, 0, 0, "led5 off");
    assert_rgb(idle_brake_led(7, 699), 45, 0, 0, "led7 off");
    assert_rgb(idle_brake_led(1, 700), 75, 0, 0, "led1 next period");
}

#[test]
fn rainbow_hue_speed_matches_pitch_and_clamps() {
    let mut offset: u16 = 0;
    update_rainbow_hue(&mut offset, 0.0);
    assert_eq!(offset, 30);

    offset = 0;
    update_rainbow_hue(&mut offset, 20.0);
    assert_eq!(offset, 150);

    offset = 0;
    update_rainbow_hue(&mut offset, 40.0);
    assert_eq!(offset, 150);

    offset = 0;
    update_rainbow_hue(&mut offset, -10.0);
    assert_eq!(offset, 0u16.wrapping_sub(30));

    offset = 0;
    update_rainbow_hue(&mut offset, -100.0);
    assert_eq!(offset, 0u16.wrapping_sub(150));

    // Truncation toward zero of (speed * 10).
    offset = 0;
    update_rainbow_hue(&mut offset, 1.25);
    assert_eq!(offset, 37);

    offset = 0;
    update_rainbow_hue(&mut offset, -1.25);
    assert_eq!(offset, 22);

    // uint16_t wrap-around in both directions.
    offset = 65500;
    update_rainbow_hue(&mut offset, 40.0);
    assert_eq!(offset, 114);

    offset = 50;
    update_rainbow_hue(&mut offset, -100.0);
    assert_eq!(offset, 50u16.wrapping_sub(150));
}

#[test]
fn rainbow_color_matches_fastled_rainbow_wheel() {
    assert_rgb(hue_to_rgb_rainbow(0), 255, 0, 0, "hue 0");
    assert_rgb(hue_to_rgb_rainbow(32), 171, 85, 0, "hue 32");
    assert_rgb(hue_to_rgb_rainbow(64), 171, 170, 0, "hue 64");
    assert_rgb(hue_to_rgb_rainbow(85), 59, 226, 0, "hue 85");
    assert_rgb(hue_to_rgb_rainbow(96), 0, 255, 0, "hue 96");
    assert_rgb(hue_to_rgb_rainbow(128), 0, 171, 85, "hue 128");
    assert_rgb(hue_to_rgb_rainbow(160), 0, 0, 255, "hue 160");
    assert_rgb(hue_to_rgb_rainbow(170), 26, 0, 229, "hue 170");
    assert_rgb(hue_to_rgb_rainbow(192), 85, 0, 171, "hue 192");
    assert_rgb(hue_to_rgb_rainbow(224), 170, 0, 85, "hue 224");
    assert_rgb(hue_to_rgb_rainbow(255), 253, 0, 2, "hue 255");
}

#[test]
fn rainbow_led_hue_steps_by_28_and_base_hue_wraps() {
    for k in 0..SECTION_RAINBOW_COUNT {
        let actual = rainbow_led_color(0, k);
        let expected = hue_to_rgb_rainbow(k * 28);
        assert_eq!(actual, expected, "k={k}");
    }

    let offset: u16 = 65535;
    for k in 0..SECTION_RAINBOW_COUNT {
        let hue = ((offset / 10) as u8).wrapping_add(k * 28);
        assert_eq!(
            rainbow_led_color(offset, k),
            hue_to_rgb_rainbow(hue),
            "k={k}"
        );
    }
}

#[test]
fn frame_brake_section_follows_state() {
    let mut frame = LedFrame::default();

    // PENDING shows the idle pattern (brake light must NOT be on yet).
    compute_led_frame(&mut frame, BrakeState::Pending, 0, 0);
    assert_rgb(frame.leds[0], 45, 0, 0, "pending led0");
    assert_rgb(frame.leds[1], 75, 0, 0, "pending led1");
    assert_rgb(frame.leds[8], 45, 0, 0, "pending led8");
    assert_rgb(frame.leds[9], 255, 0, 0, "rainbow start");
    let rainbow_end = hue_to_rgb_rainbow(8 * 28);
    assert_rgb(frame.leds[17], rainbow_end.r, rainbow_end.g, rainbow_end.b, "rainbow end");

    // IDLE after blink on-time -> odd LED at base brightness.
    compute_led_frame(&mut frame, BrakeState::Idle, 300, 0);
    assert_rgb(frame.leds[0], 45, 0, 0, "idle led0");
    assert_rgb(frame.leds[1], 45, 0, 0, "idle led1");
    assert_rgb(frame.leds[7], 45, 0, 0, "idle led7");

    // BRAKING and RELEASING: solid red (255,0,0) on all 9 brake LEDs.
    for state in [BrakeState::Braking, BrakeState::Releasing] {
        compute_led_frame(&mut frame, state, 300, 0);
        for i in SECTION_BRAKE_START..=SECTION_BRAKE_END {
            assert_rgb(frame.leds[i as usize], 255, 0, 0, "solid red");
        }
    }

    // Rainbow section uses current hue offset for all states.
    compute_led_frame(&mut frame, BrakeState::Idle, 20, 1234);
    let base_hue = (1234u16 / 10) as u8;
    for k in 0..SECTION_RAINBOW_COUNT {
        let expected = hue_to_rgb_rainbow(base_hue.wrapping_add(k * 28));
        assert_eq!(
            frame.leds[(SECTION_RAINBOW_START + k) as usize], expected,
            "k={k}"
        );
    }
}
