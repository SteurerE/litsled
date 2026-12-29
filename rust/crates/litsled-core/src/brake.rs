//! Brake detection: median -> EMA -> threshold hysteresis state machine.
//! Ported from `src/logic/brake_detector.h`.
//!
//! Braking is only armed while the sled is moving forward. `forward_speed` is
//! estimated in the state estimator using a low-beta orientation filter (the
//! main filter absorbs sustained acceleration into pitch and cannot estimate
//! speed). `IDLE -> PENDING` requires `forward_speed >=
//! BRAKE_MIN_FORWARD_SPEED_MPS`. Once braking is confirmed, the existing
//! hold/debounce state machine is latched and does not depend on speed.

use crate::estimator::BRAKE_MIN_FORWARD_SPEED_MPS;
use crate::filters::{EmaFilter, MedianFilter};

pub const BRAKE_EMA_ALPHA: f32 = 0.15;

/// Threshold with hysteresis (in m/s^2)
pub const BRAKE_THRESHOLD_ON: f32 = -1.0;
pub const BRAKE_THRESHOLD_OFF: f32 = -0.5;

/// Timing requirements (milliseconds)
pub const BRAKE_MIN_DURATION_MS: u32 = 50;
pub const BRAKE_DEBOUNCE_MS: u32 = 50;
pub const BRAKE_HOLD_TIME_MS: u32 = 1000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BrakeState {
    Idle = 0,
    Pending = 1,
    Braking = 2,
    Releasing = 3,
}

#[derive(Clone, Copy, Debug)]
pub struct BrakeDetector {
    pub state: BrakeState,
    pub median_filter: MedianFilter,
    pub ema_filter: EmaFilter,
    pub state_entry_time: u32,
    pub brake_start_time: u32,
    pub accel_forward_filtered: f32,
    pub is_braking: bool,
    pub brake_pending: bool,
}

impl Default for BrakeDetector {
    fn default() -> Self {
        Self {
            state: BrakeState::Idle,
            median_filter: MedianFilter::new(),
            ema_filter: EmaFilter::new(BRAKE_EMA_ALPHA),
            state_entry_time: 0,
            brake_start_time: 0,
            accel_forward_filtered: 0.0,
            is_braking: false,
            brake_pending: false,
        }
    }
}

impl BrakeDetector {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn update(&mut self, raw_accel_x: f32, forward_speed: f32, now_ms: u32) {
        // Stage 1: filters (median -> EMA)
        let median_filtered = self.median_filter.update(raw_accel_x);
        let filtered = self.ema_filter.update(median_filtered);
        self.accel_forward_filtered = filtered;

        // Stage 2: threshold checks and forward-motion gate
        let below_on_threshold = filtered < BRAKE_THRESHOLD_ON;
        let above_off_threshold = filtered > BRAKE_THRESHOLD_OFF;
        let moving_forward = forward_speed >= BRAKE_MIN_FORWARD_SPEED_MPS;

        // Stage 3: state machine
        match self.state {
            BrakeState::Idle => {
                if below_on_threshold && moving_forward {
                    self.state = BrakeState::Pending;
                    self.state_entry_time = now_ms;
                }
            }
            BrakeState::Pending => {
                if above_off_threshold {
                    // Released before confirmation -> back to IDLE
                    self.state = BrakeState::Idle;
                } else if now_ms.wrapping_sub(self.state_entry_time) >= BRAKE_MIN_DURATION_MS {
                    // Duration met -> confirmed braking
                    self.state = BrakeState::Braking;
                    self.brake_start_time = now_ms;
                }
            }
            BrakeState::Braking => {
                // Only allow transition to RELEASING after minimum hold time
                if above_off_threshold
                    && now_ms.wrapping_sub(self.brake_start_time) >= BRAKE_HOLD_TIME_MS
                {
                    self.state = BrakeState::Releasing;
                    self.state_entry_time = now_ms;
                }
            }
            BrakeState::Releasing => {
                if below_on_threshold {
                    // Re-engaged brake before debounce finished -> back to BRAKING
                    self.state = BrakeState::Braking;
                } else if now_ms.wrapping_sub(self.state_entry_time) >= BRAKE_DEBOUNCE_MS {
                    // Debounce complete -> back to IDLE
                    self.state = BrakeState::Idle;
                }
            }
        }

        // Stage 4: output flags
        self.is_braking = self.state == BrakeState::Braking;
        self.brake_pending = self.state == BrakeState::Pending;
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}
