//! WS2812B driver for the existing D6 (PD6) wiring.
//!
//! D6 is not routed to any hardware peripheral capable of WS2812 output
//! (hardware SPI is fixed to D11 MOSI / D13 SCK), so this uses cycle-counted
//! inline-assembly bit-banging from `rustyfarian-avr-ws2812`. The driver
//! disables interrupts for the ~540 us frame (18 LEDs), matching the timing
//! trade-off of the previous FastLED configuration.

use litsled_core::led::{Rgb8, NUM_LEDS};
use rgb::RGB8;
use rustyfarian_avr_ws2812::{ports, Ws2812BitBang};

pub struct Ws2812<P> {
    inner: Ws2812BitBang<P, { ports::PORTD }, 6>,
}

impl<P> Ws2812<P> {
    pub fn new(pin: P) -> Self {
        Self {
            inner: Ws2812BitBang::new(pin),
        }
    }

    /// Send one 18-LED frame. Call at most once per 20 ms refresh.
    pub fn write_frame(&mut self, pixels: &[Rgb8; NUM_LEDS]) -> bool {
        let mut colors = [RGB8::new(0, 0, 0); NUM_LEDS];
        for (i, pixel) in pixels.iter().enumerate() {
            colors[i] = RGB8::new(pixel.r, pixel.g, pixel.b);
        }
        self.inner.set_pixels_slice(&colors).is_ok()
    }
}
