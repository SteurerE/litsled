//! 1 ms system tick using Timer0 in CTC mode (ATmega328P @ 16 MHz).
//!
//! Interrupts are disabled during WS2812 output (same as the C++ firmware's
//! `FASTLED_ALLOW_INTERRUPTS=0`), so a tick can be missed per LED frame.

use core::cell::Cell;

use avr_device::interrupt::Mutex;

// 16 MHz / 64 = 250 kHz; 250 ticks = 1.000 ms.
const PRESCALER_COUNTS: u16 = 250;

static MILLIS_COUNTER: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));

pub fn millis_init(tc0: arduino_hal::pac::TC0) {
    tc0.tccr0a().write(|w| w.wgm0().ctc());
    // CTC period is OCR0A + 1 ticks.
    tc0.ocr0a().write(|w| w.set((PRESCALER_COUNTS - 1) as u8));
    tc0.tccr0b().write(|w| w.cs0().prescale_64());
    tc0.timsk0().write(|w| w.ocie0a().set_bit());

    avr_device::interrupt::free(|cs| {
        MILLIS_COUNTER.borrow(cs).set(0);
    });
}

#[avr_device::interrupt(atmega328p)]
fn TIMER0_COMPA() {
    avr_device::interrupt::free(|cs| {
        let counter = MILLIS_COUNTER.borrow(cs);
        counter.set(counter.get().wrapping_add(1));
    });
}

pub fn millis() -> u32 {
    avr_device::interrupt::free(|cs| MILLIS_COUNTER.borrow(cs).get())
}
