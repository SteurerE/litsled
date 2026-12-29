# litsled 🛷🌈

**An adaptive sled light system for people who don't brake.**

*Wer bremst, verliert.* — Hermann Maier

## Background

This project evolved out of my shared passion for night sledging, often together with my brother and friends. We both enjoy the thrill of speeding downhill—sometimes at questionable speeds—on occasionally icy slopes, preferably in the dark. To improve visibility (and style), it became clear to us that upgrading our sleds with an adaptive light system, including a brake detection mechanism, was absolutely necessary. That’s why we created this project during the winter holidays of 2025/26. The system has been proven in real-world conditions, with the first test run taking place on January 3rd, 2026, near the Klagenfurter Hütte in Carinthia, Austria.

## Features

- 🛑 **Angle-aware adaptive brake light** — Detects braking actions based on gravity compensated and filtered accelerometer readings of the MPU6050 IMU chip.
- 🌈 **Speed Rainbow underbody light** — Underbody LEDs are animated based on pitch angle of the sled, the faster you go the higher the refresh rate.

## Software

The firmware includes IMU readout functionality, fusion of accelerometer/gyroscope using [Madgwick filter](https://courses.cs.washington.edu/courses/cse466/14au/labs/l4/madgwick_internal_report.pdf), brake detection and LED control logic. The accelerometer and gyroscope biases can be calibrated and stored in EEPROM. PR's are welcome!

Two variants target the same hardware and wiring (LED strip on D6):

| Variant | Flash | Static RAM | IMU update rate* |
|---|---|---|---|
| C++ (PlatformIO, `src/`) | 22,124 B | 811 B | ~262 Hz |
| Rust (Cargo, `rust/`) | 21,284 B | 817 B | ~200 Hz |

\*Measured on the same Arduino Nano (ATmega328P, 16 MHz). Usable budget: 30,720 B flash / 2,048 B RAM.

## Hardware

Some custom housings were designed and 3D printed to incorporate the microntroller/IMU and the battery. If there is time this section will be updated so that a similiar system can easily be build by yourself or your grandparents.

### List of hardware components

- Low-cost microcontroller [Arduino Nano](https://www.amazon.de/dp/B0DBLWF5W6?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1)
- Consumer grade IMU [MPU6050](https://www.amazon.de/dp/B07XRK5FHP?ref=ppx_yo2ov_dt_b_fed_asin_title)
- WS2812B LED strips(IP68 2m variant, can be found on various sited like AliExpress, Amazon, ...)
- [Small power bank](https://www.amazon.de/dp/B0BHZ6RY6C?ref=ppx_yo2ov_dt_b_fed_asin_title)
- [IP68 rated USB-C connector](https://www.amazon.de/dp/B0DWSJCYSJ?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1)
- [USB-C cables](amazon.de/dp/B0BF4ZSFT1?ref=ppx_yo2ov_dt_b_fed_asin_title)

## Build

### C++ (PlatformIO)

```bash
brew install platformio
cd litsled
pio run --target upload
```

### Rust (Cargo)

Prerequisites: `rustup` (the pinned nightly and `rust-src` are installed automatically from `rust/rust-toolchain.toml`) and the native AVR linker/uploader:

```bash
brew tap osx-cross/avr
brew trust osx-cross/avr
brew install osx-cross/avr/avr-gcc@9 avrdude
```

```bash
cd rust
cargo test -p litsled-core      # host unit tests, golden fixtures, emulator tests
cargo fw                        # build production firmware
avr-objcopy -O ihex -R .eeprom target/avr-none/release/litsled-fw.elf /tmp/litsled-fw.hex
avrdude -c arduino -p atmega328p -P /dev/cu.usbserial-XXXX -b 115200 -U flash:w:/tmp/litsled-fw.hex:i
```

With `ravedude` installed (`cargo install ravedude`), `cargo fwr` builds and flashes in one step. The workspace contains `rust/crates/litsled-core` (no_std logic + host tests) and `rust/crates/litsled-fw` (AVR firmware).

**HIL test mode:** `cargo fw-hil` builds a test firmware that injects emulated MPU6050 data (datasheet noise, vibration, bumps and riding scenarios) into the normal pipeline without touching the IMU or EEPROM. Flash it the same way and open a 115200 baud console: `1`–`9` and `0` select scenarios (`flat_idle`, `downhill_mild`, `downhill_steep_uphill`, `soft_brake`, `hard_brake`, `threshold_edge`, `bump_rejection`, `carve`, `full_run`, `reverse_motion`), `n` next, `r` restart, `p` pause, `a` auto-cycle, `?` menu.

Notes:
- The Rust firmware uses a cycle-exact WS2812 bit-bang driver on D6 (interrupts disabled for the ~540 µs frame, like FastLED with `FASTLED_ALLOW_INTERRUPTS=0`).
- Brake detection only arms while moving forward (forward speed ≥0.5 m/s via a low-beta Madgwick filter); rearward acceleration/rolling backwards stays IDLE.
- EEPROM calibration layout is byte-compatible between the C++ and Rust firmware.
