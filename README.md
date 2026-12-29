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
| C++ (PlatformIO, `src/`) | 22,124 B | 811 B | ~262 Hz† |
| Rust (Cargo, `rust/`) | 21,284 B | 817 B | ~200 Hz |

\*Measured IMU loop rate on the same Arduino Nano (ATmega328P, 16 MHz; nominal cadence 500 Hz, CPU-limited). \†C++ rate was measured before the velocity-filter change and has not been re-measured. Usable budget: 30,720 B flash / 2,048 B RAM.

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

Requires `rustup` and native AVR tools (`brew tap osx-cross/avr && brew trust osx-cross/avr && brew install osx-cross/avr/avr-gcc@9 avrdude`); the pinned nightly/`rust-src` comes from `rust/rust-toolchain.toml`.

```bash
cd rust
cargo test -p litsled-core   # host tests
cargo fw                     # build production firmware
cargo fw-hil                 # build HIL test firmware (emulated IMU, no sensor)
avr-objcopy -O ihex -R .eeprom target/avr-none/release/litsled-fw.elf /tmp/litsled-fw.hex
avrdude -c arduino -p atmega328p -P /dev/cu.usbserial-XXXX -b 115200 -U flash:w:/tmp/litsled-fw.hex:i
```

`cargo install ravedude` adds `cargo fwr` (build + flash). HIL mode runs 10 selectable riding scenarios over the 115200 baud serial console (`1`–`9`, `0`, `?` for help) without touching the IMU or EEPROM. Brake detection is forward-only (needs ≥0.5 m/s forward speed); the EEPROM calibration format is shared with the C++ firmware.
