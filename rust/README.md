# litsled Rust firmware

Experimental Rust port of the firmware. The original PlatformIO C++ project
remains at the repository root as the reference implementation.

## Wiring

Unchanged from the C++ build:

- LED strip `DIN` → **D6 (PD6)**
- MPU6050: SDA → A4, SCL → A5; serial debug at 115200 baud

The WS2812B driver uses cycle-exact inline-assembly bit-banging (Adafruit
NeoPixel timing, 20 cycles/bit, whole byte in one asm block) on D6 because D6
is not connected to any hardware peripheral capable of WS2812 output (hardware
SPI is fixed to D11 MOSI / D13 SCK). Interrupts are disabled for the ~540 us
frame, matching the previous FastLED configuration.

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
cargo test -p litsled-core     # host unit tests + shared golden fixtures + emulator tests
cargo fw                       # build production AVR firmware (avr-none, build-std=core)
cargo fw-hil                   # build HIL test-mode firmware (feature `hil`)
avr-size -C --mcu=atmega328p target/avr-none/release/litsled-fw.elf
cargo fwr                      # build + flash + run via ravedude
cargo fwr-hil                  # build + flash HIL test mode via ravedude
```

Manual flashing alternative:

```sh
avr-objcopy -O ihex -R .eeprom target/avr-none/release/litsled-fw.elf firmware.hex
avrdude -c arduino -p atmega328p -P /dev/cu.usbserial-XXXX -b 115200 -U flash:w:firmware.hex:i
```

## Measurements

| Build | Flash | Static RAM |
|---|---|---|
| C++ (avr-gcc 7.3.0) | 22,124 B | 811 B |
| Rust production (nightly-2026-10-31) | 21,284 B | 817 B |
| Rust HIL test build (`--features hil`) | 29,336 B | 555 B |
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
- Measured update rate: ~200 Hz (Rust production) vs ~262 Hz (C++ reference).
  The Rust build uses `opt-level = "z"` and a second low-beta Madgwick filter
  for the forward-speed gate.
- Forward-only braking verified via HIL: `soft_brake` / `hard_brake` trigger
  at 1.5 s with the expected 50 ms confirm, 1 s hold, 50 ms debounce;
  `reverse_motion` stays IDLE.
- Still manual: visual LED check and brake-light activation require physically
  moving/tilting the sled (not possible from serial).

## HIL test mode (IMU emulator)

`cargo fw-hil` builds a separate firmware image from `litsled-core::sim` that
injects synthetic MPU6050 raw samples into the full pipeline (scaling ->
Madgwick -> brake detector -> LED frame -> D6 WS2812 output). It does **not**
initialise or read the real MPU6050 and **never touches EEPROM calibration**.

The emulator models MPU6050 ±2 g / ±250 °/s ranges and quantization, datasheet
noise density (accel 400 µg/√Hz, gyro 0.005 °/s/√Hz at 98 Hz DLPF), first-order
DLPF attenuation of vibration bands, a small residual gyro bias, terrain
vibration and short bumps. Deterministic PRNG seeds make runs repeatable.

Serial menu at 115200 baud:

- `1`..`9` and `0` select scenarios 1–10, `n` next, `r` restart,
  `p` pause/resume, `a` toggle auto-cycle (advances after scenario end + 1 s),
  `?` menu.
- Status lines print scenario name, simulated time, pitch/roll, linear X accel,
  estimated forward speed and brake state; expected LED behaviour is listed
  below.

Brake detection is gated to forward motion: a low-beta Madgwick filter feeds a
forward-speed estimate (minimum 0.5 m/s), and `IDLE -> PENDING` only fires while
the sled moves forward. Rearward acceleration or rolling backwards stays IDLE.
Once braking starts, the existing 1 s hold / 50 ms debounce state machine is
latched. The forward axis is assumed to be +X; if the sensor is mounted
reversed, set `VELOCITY_FILTER`/`FORWARD` sign constants accordingly (see
`estimator.rs`).

| # | Scenario | Duration | Expected LEDs / state |
|---|---|---|---|
| 1 | `flat_idle` | 5 s | IDLE; idle blink 700 ms period / 250 ms on; rainbow slow (+30/update) |
| 2 | `downhill_mild` | 8 s | pitch 0→8→0; rainbow speeds up (~+78/update) |
| 3 | `downhill_steep_uphill` | 10 s | pitch +25° then −30°; rainbow clamps at +150 then reverses to −150 |
| 4 | `soft_brake` | 6 s | forward push, then −2.2 m/s² for 0.6 s → PENDING → BRAKE! → RELEASING → IDLE; solid red brake LEDs during BRAKING/RELEASING |
| 5 | `hard_brake` | 6 s | forward push, then −4.0 m/s² for 1 s → same timeline, stronger onset |
| 6 | `threshold_edge` | 5 s | forward push, then sub-threshold and hysteresis-band pulses + 30 ms dip → PENDING cancelled within 50 ms; never BRAKING |
| 7 | `bump_rejection` | 6 s | 1.2–1.3 g short bumps every 700 ms → median filter rejects; stays IDLE |
| 8 | `carve` | 8 s | pitch 15°, roll ±12°, yaw ±45 °/s, vibration → rainbow varies with pitch, IDLE |
| 9 | `full_run` | 20 s | push → downhill → hard brake → release → uphill → idle; one brake cycle |
| 10 (`0`) | `reverse_motion` | 6 s | backward acceleration only → forward-speed gate keeps it IDLE |

Manual flash example:

```sh
cargo fw-hil
avr-objcopy -O ihex -R .eeprom target/avr-none/release/litsled-fw.elf /tmp/litsled-hil.hex
avrdude -c arduino -p atmega328p -P /dev/cu.usbserial-XXXX -b 115200 -U flash:w:/tmp/litsled-hil.hex:i
```

After bench testing, flash the production image again with `cargo fw`.
