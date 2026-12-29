#![no_std]
//! Hardware-independent logic for the litsled firmware.
//!
//! Mirrors the C++ reference implementation in `src/logic/` and is verified
//! on the host against the shared golden fixtures in `tests/fixtures/`.

pub mod brake;
pub mod calibration;
pub mod estimator;
pub mod filters;
pub mod format;
pub mod led;
pub mod madgwick;
pub mod math;
pub mod sim;
