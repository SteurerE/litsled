#![no_std]
#![no_main]
#![feature(abi_avr_interrupt)]
#![feature(asm_experimental_arch)]

mod clock;
#[cfg(not(feature = "hil"))]
mod mpu6050;
mod ws2812;

use arduino_hal::prelude::*;
use litsled_core::brake::{BrakeDetector, BrakeState};
#[cfg(not(feature = "hil"))]
use litsled_core::calibration::{self, CalibrationData, DecodeStatus, DATA_SIZE, EEPROM_MAGIC};
#[cfg(not(feature = "hil"))]
use litsled_core::estimator::scale_raw_motion;
use litsled_core::estimator::{AttitudeSample, StateEstimator};
use litsled_core::format::format_fixed;
use litsled_core::led::{compute_led_frame, update_rainbow_hue, LedFrame};
#[cfg(not(feature = "hil"))]
use litsled_core::math::fabsf;
#[cfg(not(feature = "hil"))]
use mpu6050::Mpu6050;
use panic_halt as _;
#[cfg(feature = "hil")]
use litsled_core::sim::{
    Player, ScenarioId, GYRO_BIAS_RESIDUAL_X_DPS, GYRO_BIAS_RESIDUAL_Y_DPS,
    GYRO_BIAS_RESIDUAL_Z_DPS, NUM_SCENARIOS,
};
use ufmt::uWrite;
use ws2812::Ws2812;

#[cfg(not(feature = "hil"))]
const EEPROM_CAL_ADDR: u16 = 0;
const SAMPLE_RATE_HZ: f32 = 500.0;
const LED_UPDATE_INTERVAL_MS: u32 = 20;

fn state_name(state: BrakeState) -> &'static str {
    match state {
        BrakeState::Idle => "IDLE",
        BrakeState::Pending => "PENDING",
        BrakeState::Braking => "BRAKE!",
        BrakeState::Releasing => "RELEASING",
    }
}

fn write_fixed<S: uWrite>(serial: &mut S, value: f32, decimals: u8) {
    let mut buf = [0u8; 16];
    let text = format_fixed(value, decimals, &mut buf);
    let _ = serial.write_str(text);
}

#[cfg(not(feature = "hil"))]
fn print_status<S: uWrite>(
    serial: &mut S,
    pitch: f32,
    roll: f32,
    accel_x: f32,
    detector: &BrakeDetector,
    update_rate: f32,
) {
    write_fixed(serial, pitch, 1);
    let _ = serial.write_str("\t");
    write_fixed(serial, roll, 1);
    let _ = serial.write_str("\t");
    write_fixed(serial, accel_x, 2);
    let _ = serial.write_str("\t");
    let _ = ufmt::uwrite!(serial, "{}\t", update_rate as i32);
    let _ = ufmt::uwrite!(serial, "{}\r\n", state_name(detector.state));
}

#[cfg(not(feature = "hil"))]
fn calibrate<S: uWrite>(
    serial: &mut S,
    mpu: &mut Mpu6050<arduino_hal::I2c>,
) -> CalibrationData {
    let _ = serial.write_str("Calibrating (keep FLAT & STILL 2 sec)...\r\n");
    let mut gx_sum: i32 = 0;
    let mut gy_sum: i32 = 0;
    let mut gz_sum: i32 = 0;
    let mut ax_sum: i32 = 0;
    let mut ay_sum: i32 = 0;
    let mut az_sum: i32 = 0;
    const SAMPLES: i32 = 200; // 2 seconds

    for _ in 0..SAMPLES {
        if let Ok(sample) = mpu.read_motion() {
            gx_sum += sample.gx as i32;
            gy_sum += sample.gy as i32;
            gz_sum += sample.gz as i32;
            ax_sum += sample.ax as i32;
            ay_sum += sample.ay as i32;
            az_sum += sample.az as i32;
        }
        arduino_hal::delay_ms(10);
    }

    let cal = CalibrationData {
        magic: EEPROM_MAGIC,
        gyro_bias_x: calibration::gyro_bias_from_sum(gx_sum, SAMPLES),
        gyro_bias_y: calibration::gyro_bias_from_sum(gy_sum, SAMPLES),
        gyro_bias_z: calibration::gyro_bias_from_sum(gz_sum, SAMPLES),
        accel_offset_x: calibration::accel_offset_x_from_sum(ax_sum, SAMPLES),
        accel_offset_y: calibration::accel_offset_y_from_sum(ay_sum, SAMPLES),
        accel_offset_z: calibration::accel_offset_z_from_sum(az_sum, SAMPLES),
        checksum: 0,
    };

    let _ = ufmt::uwrite!(
        serial,
        "Accel offsets: {}, {}, {}\r\n",
        cal.accel_offset_x,
        cal.accel_offset_y,
        cal.accel_offset_z
    );
    let _ = serial.write_str("Calibration complete!\r\n");
    cal
}

#[cfg(not(feature = "hil"))]
fn load_calibration<S: uWrite>(
    serial: &mut S,
    eeprom: &mut arduino_hal::Eeprom,
) -> Option<CalibrationData> {
    let mut bytes = [0u8; DATA_SIZE];
    let _ = eeprom.read(EEPROM_CAL_ADDR, &mut bytes);
    match calibration::deserialize(&bytes) {
        Ok(cal) => {
            let _ = serial.write_str("Loaded calibration from EEPROM\r\n");
            Some(cal)
        }
        Err(DecodeStatus::BadMagic) => {
            let _ = serial.write_str("EEPROM: No valid magic number\r\n");
            None
        }
        Err(DecodeStatus::BadChecksum) => {
            let _ = serial.write_str("EEPROM: Checksum mismatch\r\n");
            None
        }
        Err(DecodeStatus::Ok) => None, // unreachable: Ok is never an error
    }
}

#[cfg(not(feature = "hil"))]
fn save_calibration<S: uWrite>(
    serial: &mut S,
    eeprom: &mut arduino_hal::Eeprom,
    cal: &CalibrationData,
) {
    let bytes = calibration::serialize(cal);
    for (i, &byte) in bytes.iter().enumerate() {
        let addr = EEPROM_CAL_ADDR + i as u16;
        // Only write changed bytes (matches EEPROM.put / update behavior).
        if eeprom.read_byte(addr) != byte {
            eeprom.write_byte(addr, byte);
        }
    }
    let _ = serial.write_str("Calibration saved to EEPROM\r\n");
}

#[cfg(not(feature = "hil"))]
fn init_mpu6050<S: uWrite>(
    serial: &mut S,
    mpu: &mut Mpu6050<arduino_hal::I2c>,
    estimator: &mut StateEstimator,
    eeprom: &mut arduino_hal::Eeprom,
) -> bool {
    let _ = serial.write_str("Initializing MPU6050...\r\n");
    let _ = mpu.initialize();

    let _ = serial.write_str("Testing MPU6050 connection... ");
    if !matches!(mpu.test_connection(), Ok(true)) {
        let _ = serial.write_str("FAILED\r\n");
        return false;
    }
    let _ = serial.write_str("OK\r\n");

    // +-250 deg/s, +-2g (set in initialize), 500 Hz sample rate, 98 Hz DLPF.
    let _ = mpu.configure();

    // Initialize Madgwick filter
    estimator.begin(SAMPLE_RATE_HZ);

    let cal = match load_calibration(serial, eeprom) {
        Some(cal) => cal,
        None => {
            let _ = serial.write_str("No stored calibration found.\r\n");
            let cal = calibrate(serial, mpu);
            save_calibration(serial, eeprom, &cal);
            cal
        }
    };

    estimator.gyro_bias_x = cal.gyro_bias_x;
    estimator.gyro_bias_y = cal.gyro_bias_y;
    estimator.gyro_bias_z = cal.gyro_bias_z;

    let _ = serial.write_str("Using gyro bias (deg/s): ");
    write_fixed(serial, cal.gyro_bias_x, 2);
    let _ = serial.write_str(", ");
    write_fixed(serial, cal.gyro_bias_y, 2);
    let _ = serial.write_str(", ");
    write_fixed(serial, cal.gyro_bias_z, 2);
    let _ = serial.write_str("\r\n");

    // Extended warmup - run until filter converges
    let _ = serial.write_str("Warming up Madgwick filter");
    let mut last_pitch = 0.0f32;
    let mut last_roll = 0.0f32;
    let mut stable_count = 0u8;

    for i in 0..1000 {
        if let Ok(sample) = mpu.read_motion() {
            let s =
                scale_raw_motion(&sample, cal.gyro_bias_x, cal.gyro_bias_y, cal.gyro_bias_z);
            estimator
                .filter
                .update_imu(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);
        }

        if i % 50 == 49 {
            let _ = serial.write_str(".");
            let pitch = estimator.filter.get_pitch();
            let roll = estimator.filter.get_roll();

            if fabsf(pitch - last_pitch) < 0.5 && fabsf(roll - last_roll) < 0.5 {
                stable_count += 1;
                if stable_count >= 3 {
                    let _ = serial.write_str(" OK!\r\n");
                    break;
                }
            } else {
                stable_count = 0;
            }
            last_pitch = pitch;
            last_roll = roll;
        }
        arduino_hal::delay_ms(2);
    }
    let _ = serial.write_str("Madgwick filter ready!\r\n");
    true
}


#[cfg(feature = "hil")]
fn print_hil_menu<S: uWrite>(serial: &mut S) {
    let _ = serial.write_str("Scenarios:\r\n");
    for (idx, id) in ScenarioId::ALL.iter().enumerate() {
        let _ = ufmt::uwrite!(serial, "  {}. ", (idx + 1) as u32);
        let _ = serial.write_str(id.name());
        let _ = ufmt::uwrite!(serial, " ({} ms)\r\n", id.duration_ms());
    }
    let _ = serial.write_str("keys: 1-9,0 select  n=next  r=restart  p=pause  a=auto-cycle  ?=menu\r\n");
}

#[cfg(feature = "hil")]
fn hil_print_status<S: uWrite>(
    serial: &mut S,
    scenario: ScenarioId,
    sim_ms: u32,
    pitch: f32,
    roll: f32,
    accel_x: f32,
    speed: f32,
    detector: &BrakeDetector,
) {
    let _ = serial.write_str(scenario.name());
    let _ = ufmt::uwrite!(serial, " t={}ms\t", sim_ms);
    write_fixed(serial, pitch, 1);
    let _ = serial.write_str("\t");
    write_fixed(serial, roll, 1);
    let _ = serial.write_str("\t");
    write_fixed(serial, accel_x, 2);
    let _ = serial.write_str("\t");
    write_fixed(serial, speed, 1);
    let _ = serial.write_str("\t");
    let _ = ufmt::uwrite!(serial, "{}\r\n", state_name(detector.state));
}

#[arduino_hal::entry]
fn main() -> ! {
    let dp = arduino_hal::Peripherals::take().unwrap();
    let pins = arduino_hal::pins!(dp);

    // LED strip data stays on D6 (PD6); bit-banged because D6 has no
    // hardware peripheral suitable for WS2812 output.
    let led_pin = pins.d6.into_output();
    #[cfg(not(feature = "hil"))]
    let (sda, scl, sda_float_high, scl_float_high) = {
        let sda = pins.a4.into_floating_input();
        let scl = pins.a5.into_floating_input();
        let sda_high = sda.is_high();
        let scl_high = scl.is_high();
        (
            sda.into_pull_up_input(),
            scl.into_pull_up_input(),
            sda_high,
            scl_high,
        )
    };
    let mut serial = arduino_hal::default_serial!(dp, pins, 115200);
    let mut ws = Ws2812::new(led_pin);

    let mut estimator = StateEstimator::new();
    let mut detector = BrakeDetector::new();
    let mut hue_offset: u16 = 0;
    let mut frame = LedFrame::default();

    clock::millis_init(dp.TC0);
    // Enable interrupts globally
    unsafe { avr_device::interrupt::enable() };

    arduino_hal::delay_ms(100); // Brief delay for serial to initialize

    #[cfg(not(feature = "hil"))]
    {
        // I2C bus recovery: if the MCU was reset mid-transaction, a slave may
        // still hold SDA low. Clock SCL nine times, then issue a STOP.
        let mut sda_od = sda.into_opendrain_high();
        let mut scl_od = scl.into_opendrain_high();
        for _ in 0..9 {
            scl_od.set_low();
            arduino_hal::delay_us(5);
            scl_od.set_high();
            arduino_hal::delay_us(5);
        }
        scl_od.set_high();
        arduino_hal::delay_us(5);
        sda_od.set_low();
        arduino_hal::delay_us(5);
        sda_od.set_high();
        arduino_hal::delay_us(5);
        let sda = sda_od.into_pull_up_input();
        let scl = scl_od.into_pull_up_input();

        let mut mpu = Mpu6050::new(arduino_hal::I2c::new(dp.TWI, sda, scl, 400_000));
        let mut eeprom = arduino_hal::Eeprom::new(dp.EEPROM);

        let _ = serial.write_str("Project Rodel Racelight - IMU Data Logger\r\n");
        let _ = serial.write_str("==========================================\r\n");

        let imu_available = init_mpu6050(&mut serial, &mut mpu, &mut estimator, &mut eeprom);
        if !imu_available {
            let _ = serial
                .write_str("WARNING: MPU6050 not detected! Running in LED-only mode.\r\n");
            let _ = serial
                .write_str("Connect IMU and reset, or continue without brake detection.\r\n");
            let _ = ufmt::uwrite!(
                &mut serial,
                "I2C idle floating SDA={} SCL={}\r\n",
                sda_float_high as u8,
                scl_float_high as u8
            );
            let _ = serial.write_str("I2C scan (ACK):");
            for addr in 0x08u8..=0x77u8 {
                if mpu.probe(addr) {
                    let _ = ufmt::uwrite!(&mut serial, " {}", addr);
                }
            }
            let _ = serial.write_str("\r\n");
        }

        // Clear all LEDs on boot.
        let _ = ws.write_frame(&frame.leds);

        let _ = serial.write_str("\r\nSystem ready. Send 'c' to recalibrate.\r\n\r\n");
        let _ = serial.write_str("Pitch\tRoll\tLinX\tRate\tBrake\r\n");

        let mut last_update_ms: u32 = 0;
        let mut update_count: u32 = 0;
        let mut last_rate_check_ms: u32 = 0;
        let mut actual_update_rate: f32 = 0.0;
        let mut last_led_update_ms: u32 = 0;
        let mut last_print_ms: u32 = 0;
        let mut last_print_state = BrakeState::Idle;
        let mut attitude = AttitudeSample::default();

        loop {
            // Check for serial commands (e.g., 'c' to recalibrate)
            if let Ok(cmd) = serial.read() {
                if cmd == b'c' || cmd == b'C' {
                    let _ = serial.write_str("\r\n=== Recalibration requested ===\r\n");
                    let cal = calibrate(&mut serial, &mut mpu);
                    save_calibration(&mut serial, &mut eeprom, &cal);

                    estimator.gyro_bias_x = cal.gyro_bias_x;
                    estimator.gyro_bias_y = cal.gyro_bias_y;
                    estimator.gyro_bias_z = cal.gyro_bias_z;

                    // Re-warm the Madgwick filter
                    let _ = serial.write_str("Warming up filter...\r\n");
                    for _ in 0..50 {
                        if let Ok(sample) = mpu.read_motion() {
                            let s = scale_raw_motion(
                                &sample,
                                cal.gyro_bias_x,
                                cal.gyro_bias_y,
                                cal.gyro_bias_z,
                            );
                            estimator.filter.update_imu(
                                s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g,
                            );
                        }
                        arduino_hal::delay_ms(10);
                    }
                    let _ = serial.write_str("Ready!\r\n\r\n");
                }
            }

            let now_ms = clock::millis();

            // Update IMU at 500 Hz and print data at reduced rate
            if imu_available {
                let elapsed_ms = now_ms.wrapping_sub(last_update_ms);
                if elapsed_ms >= 2 {
                    last_update_ms = now_ms;
                    update_count = update_count.wrapping_add(1);
                    let rate_elapsed = now_ms.wrapping_sub(last_rate_check_ms);
                    if rate_elapsed >= 1000 {
                        actual_update_rate = update_count as f32 * 1000.0 / rate_elapsed as f32;
                        update_count = 0;
                        last_rate_check_ms = now_ms;
                    }

                    let mut dt = elapsed_ms as f32 / 1000.0;
                    if dt > 0.1 {
                        dt = 0.002;
                    }
                    estimator.set_delta_time(dt);

                    if let Ok(sample) = mpu.read_motion() {
                        attitude = estimator.update(&sample);
                        detector.update(attitude.brake_accel_x, attitude.forward_speed, now_ms);
                    }
                }

                let state_changed = detector.state != last_print_state;
                if state_changed || now_ms.wrapping_sub(last_print_ms) >= 500 {
                    last_print_ms = now_ms;
                    last_print_state = detector.state;
                    print_status(
                        &mut serial,
                        estimator.pitch(),
                        estimator.roll(),
                        attitude.accel_x,
                        &detector,
                        actual_update_rate,
                    );
                }
            }

            // Update LED display at 50 Hz
            let now_ms = clock::millis();
            if now_ms.wrapping_sub(last_led_update_ms) >= LED_UPDATE_INTERVAL_MS {
                last_led_update_ms = now_ms;
                update_rainbow_hue(&mut hue_offset, estimator.pitch());
                compute_led_frame(&mut frame, detector.state, now_ms, hue_offset);
                let _ = ws.write_frame(&frame.leds);
            }
        }
    }

    #[cfg(feature = "hil")]
    {
        let _ = serial.write_str("\r\nProject Rodel Racelight - HIL TEST MODE\r\n");
        let _ = serial.write_str("==========================================\r\n");
        let _ = serial.write_str("Synthetic MPU6050 samples; IMU/EEPROM are not used.\r\n");
        print_hil_menu(&mut serial);

        let mut scenario_index: usize = 0;
        let mut player = Player::new(ScenarioId::from_index(0).unwrap(), 0x1234_5678);
        let mut paused = false;
        let mut auto_cycle = true;
        let mut auto_gap_until: Option<u32> = None;
        let mut last_update_ms = clock::millis();
        let mut last_led_update_ms: u32 = 0;
        let mut last_print_ms: u32 = 0;
        let mut last_print_state = BrakeState::Idle;
        let mut attitude = AttitudeSample::default();

        estimator.begin(SAMPLE_RATE_HZ);
        estimator.gyro_bias_x = GYRO_BIAS_RESIDUAL_X_DPS;
        estimator.gyro_bias_y = GYRO_BIAS_RESIDUAL_Y_DPS;
        estimator.gyro_bias_z = GYRO_BIAS_RESIDUAL_Z_DPS;

        let mut announce = true;

        loop {
            let mut requested: Option<usize> = None;

            if let Ok(cmd) = serial.read() {
                match cmd {
                    b'0' => requested = Some(9),
                    b'1'..=b'9' => {
                        let idx = (cmd - b'1') as usize;
                        if idx < NUM_SCENARIOS {
                            requested = Some(idx);
                        } else {
                            let _ = serial.write_str("No such scenario\r\n");
                        }
                    }
                    b'n' | b'N' => requested = Some((scenario_index + 1) % NUM_SCENARIOS),
                    b'r' | b'R' => requested = Some(scenario_index),
                    b'p' | b'P' => {
                        paused = !paused;
                        if paused {
                            let _ = serial.write_str("PAUSED\r\n");
                        } else {
                            let _ = serial.write_str("RESUMED\r\n");
                            last_update_ms = clock::millis();
                        }
                    }
                    b'a' | b'A' => {
                        auto_cycle = !auto_cycle;
                        if auto_cycle {
                            let _ = serial.write_str("AUTO-CYCLE ON\r\n");
                        } else {
                            let _ = serial.write_str("AUTO-CYCLE OFF\r\n");
                        }
                    }
                    b'?' | b'h' | b'H' => print_hil_menu(&mut serial),
                    _ => {}
                }
            }

            let now_ms = clock::millis();

            if let Some(gap_end) = auto_gap_until {
                if now_ms >= gap_end {
                    auto_gap_until = None;
                    requested = Some((scenario_index + 1) % NUM_SCENARIOS);
                }
            }

            if let Some(idx) = requested {
                scenario_index = idx;
                let scenario = ScenarioId::from_index(idx).unwrap();
                player.switch(scenario, 0x1234_5678 ^ idx as u32);
                estimator = StateEstimator::new();
                estimator.begin(SAMPLE_RATE_HZ);
                estimator.gyro_bias_x = GYRO_BIAS_RESIDUAL_X_DPS;
                estimator.gyro_bias_y = GYRO_BIAS_RESIDUAL_Y_DPS;
                estimator.gyro_bias_z = GYRO_BIAS_RESIDUAL_Z_DPS;
                detector.reset();
                attitude = AttitudeSample::default();
                hue_offset = 0;
                auto_gap_until = None;
                paused = false;
                last_update_ms = now_ms;
                last_print_ms = now_ms.wrapping_sub(500);
                last_print_state = BrakeState::Idle;
                announce = true;
            }

            if announce {
                announce = false;
                let scenario = player.scenario();
                let _ = serial.write_str("\r\n--- ");
                let _ = serial.write_str(scenario.name());
                let _ = ufmt::uwrite!(&mut serial, " ({} ms) ---\r\n", scenario.duration_ms());
            }

            if !paused && auto_gap_until.is_none() {
                let now_ms = clock::millis();
                let elapsed_ms = now_ms.wrapping_sub(last_update_ms);
                if elapsed_ms >= 2 {
                    last_update_ms = now_ms;
                    let mut dt = elapsed_ms as f32 / 1000.0;
                    if dt > 0.1 {
                        dt = 0.002;
                    }
                    estimator.set_delta_time(dt);
                    let sample = player.next_sample(dt);
                    attitude = estimator.update(&sample);
                    detector.update(attitude.brake_accel_x, attitude.forward_speed, now_ms);

                    if player.is_done() {
                        if auto_cycle {
                            auto_gap_until = Some(now_ms.wrapping_add(1000));
                        } else {
                            paused = true;
                            let _ = serial
                                .write_str("--- scenario complete (r=restart, n=next) ---\r\n");
                        }
                    }
                }

                let now_ms = clock::millis();
                let state_changed = detector.state != last_print_state;
                if state_changed || now_ms.wrapping_sub(last_print_ms) >= 500 {
                    last_print_ms = now_ms;
                    last_print_state = detector.state;
                    hil_print_status(
                        &mut serial,
                        player.scenario(),
                        player.time_ms() as u32,
                        estimator.pitch(),
                        estimator.roll(),
                        attitude.accel_x,
                        attitude.forward_speed,
                        &detector,
                    );
                }
            }

            // Update LED display at 50 Hz
            let now_ms = clock::millis();
            if now_ms.wrapping_sub(last_led_update_ms) >= LED_UPDATE_INTERVAL_MS {
                last_led_update_ms = now_ms;
                update_rainbow_hue(&mut hue_offset, estimator.pitch());
                compute_led_frame(&mut frame, detector.state, now_ms, hue_offset);
                let _ = ws.write_frame(&frame.leds);
            }
        }
    }
}
