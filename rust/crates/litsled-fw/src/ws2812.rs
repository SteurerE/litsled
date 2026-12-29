//! Cycle-exact WS2812B driver for D6 (PD6) on ATmega328P @ 16 MHz.
//!
//! Uses Adafruit_NeoPixel's proven 800 kHz bit timing (20 cycles per bit):
//!   `1` = 13 cycles high, 7 cycles low
//!   `0` = 4 cycles high, 16 cycles low
//!
//! Unlike the previous bit-bang implementation, the entire 8-bit loop lives
//! inside one `asm!` block with balanced branch timing so the waveform does not
//! depend on compiler-generated loop overhead (which broke timing at
//! `opt-level = "z"`). PORTD is written via `sts 0x2B` (data address of PORTD).

use core::arch::asm;
use litsled_core::led::{Rgb8, NUM_LEDS};

const PORTD_DATA_ADDR: u8 = 0x2B; // PORTD I/O address 0x0B + 0x20
const LED_BIT: u8 = 6; // D6 = PD6

#[inline(never)]
#[allow(unused_assignments)]
unsafe fn send_byte(mut byte: u8, hi: u8, lo: u8) {
    let mut next = lo;
    let mut bit = 8u8;
    asm!(
        "1:",
        "sts 0x2B, {hi}",       // 2 cy: pin HIGH (T=0)
        "sbrc {byte}, 7",        // 1-2 cy
        "mov {next}, {hi}",      // 0-1 cy (balanced: total 2 cy)
        "dec {bit}",             // 1 cy (T=5)
        "sts 0x2B, {next}",      // 2 cy: keep HIGH for 1, LOW for 0 (T=7)
        "mov {next}, {lo}",      // 1 cy
        "breq 2f",               // 1-2 cy: last bit?
        "rol {byte}",            // 1 cy (T=10)
        "rjmp .+0",              // 2 cy
        "nop",                   // 1 cy
        "sts 0x2B, {lo}",        // 2 cy: pin LOW (T=15)
        "nop",                   // 1 cy
        "rjmp .+0",              // 2 cy
        "rjmp 1b",               // 2 cy (T=20)
        "2:",
        "nop",                   // 1 cy
        "rjmp .+0",              // 2 cy (T=13)
        "sts 0x2B, {lo}",        // 2 cy: pin LOW after final bit
        "nop", "nop", "nop", "nop",
        byte = inout(reg) byte,
        hi = in(reg) hi,
        lo = in(reg) lo,
        next = inout(reg) next,
        bit = inout(reg) bit,
        options(nostack),
    );
}

pub struct Ws2812<P> {
    _pin: P,
}

impl<P> Ws2812<P> {
    pub fn new(pin: P) -> Self {
        Self { _pin: pin }
    }

    /// Send one 18-LED frame (GRB order on the wire). Call at most every 20 ms.
    pub fn write_frame(&mut self, pixels: &[Rgb8; NUM_LEDS]) -> bool {
        // Preserve the other PORTD bits (serial uses PD0/PD1).
        let port = unsafe { core::ptr::read_volatile(PORTD_DATA_ADDR as *const u8) };
        let hi = port | (1u8 << LED_BIT);
        let lo = port & !(1u8 << LED_BIT);
        unsafe {
            avr_device::interrupt::free(|_| {
                for pixel in pixels.iter() {
                    send_byte(pixel.g, hi, lo);
                    send_byte(pixel.r, hi, lo);
                    send_byte(pixel.b, hi, lo);
                }
            });
        }
        true
    }
}
