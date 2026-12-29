# litsled Rust firmware

Experimental Rust port of the firmware. The original PlatformIO C++ project
remains at the repository root as the reference implementation.

## Wiring

Unchanged from the C++ build:

- LED strip `DIN` → **D6 (PD6)**
- MPU6050: SDA → A4, SCL → A5; serial debug at 115200 baud

The WS2812B driver uses cycle-counted inline-assembly bit-banging
(`rustyfarian-avr-ws2812`) because D6 is not connected to any hardware
peripheral capable of WS2812 output (hardware SPI is fixed to D11 MOSI / D13
SCK). Interrupts are disabled for the ~540 us frame, matching the previous
FastLED configuration.

## Layout

- `crates/litsled-core` — `no_std` hardware-independent logic: Madgwick filter,
  median/EMA filters, brake state machine, LED patterns and calibration EEPROM
  serialization. Host tests replay the shared golden CSV fixtures in
  `../tests/fixtures/` generated from the C++ implementation.
- `crates/litsled-fw` — AVR binary using `arduino-hal`: Timer0 1 ms tick,
  MPU6050 I2C driver, D6 bit-bang WS2812 output, EEPROM calibration storage,
  main loop and serial CLI.

## Toolchain (macOS arm64, no Rosetta)

- Rustup with the pinned nightly from `rust-toolchain.toml` (installs
  `rust-src`; needed for `-Z build-std=core` on `avr-none`).
- Native arm64 AVR linker and uploader:

  ```sh
  brew tap osx-cross/avr
  brew trust osx-cross/avr
  brew install osx-cross/avr/avr-gcc@9 avrdude
  ```

- Optional upload runner: `cargo install ravedude` (`cargo fwr`, configured in
  `Ravedude.toml` for the Nano new bootloader at 115200 baud).

## Commands (run from `rust/`)

```sh
cargo test -p litsled-core     # host unit tests + shared golden fixtures
cargo fw                       # build AVR firmware (avr-none, build-std=core)
avr-size -C --mcu=atmega328p target/avr-none/release/litsled-fw.elf
cargo fwr                      # build + flash + run via ravedude
```

Manual flashing alternative:

```sh
avr-objcopy -O ihex -R .eeprom target/avr-none/release/litsled-fw.elf firmware.hex
avrdude -c arduino -p atmega328p -P /dev/cu.usbserial-XXXX -b 115200 -U flash:w:firmware.hex:i
```

## Measurements

| Build | Flash | Static RAM |
|---|---|---|
| C++ (avr-gcc 7.3.0) | 21,228 B | 779 B |
| Rust (nightly-2026-10-31) | 22,272 B | 771 B |
| Budget | 30,720 B | 2,048 B |

Notes:

- No `libm` crate / `compiler-builtins` math is linked: `sqrtf`, `atan2f`,
  `asinf` are compact Rust implementations, and gravity compensation uses the
  quaternion-derived gravity vector (no sin/cos in the 500 Hz hot path).
  `sinf`/`cosf` are only referenced by `gravity_from_angles` in host tests.
- `crates/litsled-fw/build.rs` extracts avr-libc's assembly soft-float objects
  from `libm.a` and links them directly so they override the much slower weak
  `compiler_builtins` helpers (on-device loop went from ~78 Hz to ~351 Hz; the
  C++ reference on the same board measures ~262 Hz).
- The C++ Madgwick NaN bug on perfectly level noiseless input is fixed in both
  implementations (zero gradient guard).
- Calibration EEPROM layout (22 bytes, magic `0xCA1C`, checksum) is unchanged,
  so an existing calibrated sled keeps its stored biases.
- `arduino-hal` is pinned to git rev `0bbec46f7cfee8542f89f0257619d76cddbf835b`
  and the toolchain to `nightly-2026-10-31`.

## Hardware validation (Arduino Nano, 2026-12-29)

- Flashed via avrdude at 115200 baud; boot banner, EEPROM calibration load,
  Madgwick warm-up and 2 Hz telemetry verified over serial.
- The connected MPU6050 clone reports `WHO_AM_I = 0x98`; the driver mirrors
  the C++ check (bits 6:1, accepts 0x34 / 0x0C / 0x3A) and detects it as 0x0C.
- `'c'` serial recalibration works and the Rust-written calibration was read
  back successfully by the C++ firmware (EEPROM layout compatibility verified).
- Measured update rate: ~351 Hz (Rust) vs ~262 Hz (C++ reference).
- Still manual: visual LED check and brake-light activation require physically
  moving/tilting the sled (not possible from serial).
