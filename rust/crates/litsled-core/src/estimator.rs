//! IMU state estimation: raw MPU6050 counts -> scaled motion -> Madgwick
//! orientation -> gravity compensation -> linear acceleration.
//! Ported from `src/logic/state_estimator.h`.
//!
//! Gravity compensation uses the quaternion-derived gravity vector directly,
//! avoiding sin/cos in the 500 Hz hot path (math is identical to the angle
//! formula). Angles are computed on demand via `pitch()` / `roll()`.

use crate::madgwick::MadgwickFilter;
use crate::math::fabsf;

pub const G: f32 = 9.81; // m/s^2
pub const PI: f32 = 3.14159265358979323846;
pub const ACCEL_LSB_PER_G: f32 = 16384.0; // +-2g range
pub const GYRO_LSB_PER_DPS: f32 = 131.0; // +-250 deg/s range

/// Low-beta orientation filter used only for velocity estimation. The main
/// filter (beta 1.0) absorbs sustained linear acceleration into pitch/roll,
/// which makes it unsuitable for integrating speed. This filter trusts the
/// gyro and only slowly corrects drift from the accelerometer.
pub const VELOCITY_FILTER_BETA: f32 = 0.01;
/// Minimum forward speed (m/s) required before braking can be armed.
pub const BRAKE_MIN_FORWARD_SPEED_MPS: f32 = 0.5;
const VELOCITY_DEADBAND_MPS2: f32 = 0.15;
const VELOCITY_LEAK_MPS2: f32 = 0.2;
const VELOCITY_MAX_MPS: f32 = 40.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ImuSample {
    pub ax: i16,
    pub ay: i16,
    pub az: i16,
    pub gx: i16,
    pub gy: i16,
    pub gz: i16,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScaledMotion {
    pub ax_g: f32,
    pub ay_g: f32,
    pub az_g: f32,
    pub gx_dps: f32,
    pub gy_dps: f32,
    pub gz_dps: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AttitudeSample {
    pub raw_accel_x: f32,

    pub gravity_x: f32,
    pub gravity_y: f32,
    pub gravity_z: f32,

    pub accel_x: f32,
    pub accel_y: f32,
    pub accel_z: f32,

    /// Estimated forward speed (m/s, signed) from the low-beta velocity filter.
    pub forward_speed: f32,
    /// Gravity-compensated forward acceleration from the low-beta velocity
    /// filter. Unlike `accel_x`, it does not absorb sustained acceleration
    /// into pitch and therefore has no rebound transient at the end of a push;
    /// this is the signal used for brake detection.
    pub brake_accel_x: f32,
}

pub fn scale_raw_motion(
    raw: &ImuSample,
    gyro_bias_x: f32,
    gyro_bias_y: f32,
    gyro_bias_z: f32,
) -> ScaledMotion {
    ScaledMotion {
        ax_g: raw.ax as f32 / ACCEL_LSB_PER_G,
        ay_g: raw.ay as f32 / ACCEL_LSB_PER_G,
        az_g: raw.az as f32 / ACCEL_LSB_PER_G,
        gx_dps: (raw.gx as f32 / GYRO_LSB_PER_DPS) - gyro_bias_x,
        gy_dps: (raw.gy as f32 / GYRO_LSB_PER_DPS) - gyro_bias_y,
        gz_dps: (raw.gz as f32 / GYRO_LSB_PER_DPS) - gyro_bias_z,
    }
}

/// Reference formula used by the C++ implementation and host tests.
pub fn gravity_from_angles(pitch_deg: f32, roll_deg: f32) -> (f32, f32, f32) {
    let pitch_rad = pitch_deg * PI / 180.0;
    let roll_rad = roll_deg * PI / 180.0;
    let grav_x = -crate::math::sinf(pitch_rad) * G;
    let grav_y = crate::math::sinf(roll_rad) * crate::math::cosf(pitch_rad) * G;
    let grav_z = crate::math::cosf(roll_rad) * crate::math::cosf(pitch_rad) * G;
    (grav_x, grav_y, grav_z)
}

#[derive(Clone, Copy, Debug)]
pub struct StateEstimator {
    pub filter: MadgwickFilter,
    pub velocity_filter: MadgwickFilter,
    pub gyro_bias_x: f32,
    pub gyro_bias_y: f32,
    pub gyro_bias_z: f32,
    pub forward_speed: f32,
}

impl Default for StateEstimator {
    fn default() -> Self {
        Self {
            filter: MadgwickFilter::default(),
            velocity_filter: MadgwickFilter {
                beta: VELOCITY_FILTER_BETA,
                ..MadgwickFilter::default()
            },
            gyro_bias_x: 0.0,
            gyro_bias_y: 0.0,
            gyro_bias_z: 0.0,
            forward_speed: 0.0,
        }
    }
}

impl StateEstimator {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn begin(&mut self, sample_rate_hz: f32) {
        self.filter.begin(sample_rate_hz);
        self.velocity_filter.begin(sample_rate_hz);
    }

    pub fn set_delta_time(&mut self, dt: f32) {
        self.filter.set_delta_time(dt);
        self.velocity_filter.set_delta_time(dt);
    }

    pub fn pitch(&self) -> f32 {
        self.filter.get_pitch()
    }

    pub fn roll(&self) -> f32 {
        self.filter.get_roll()
    }

    pub fn update(&mut self, raw: &ImuSample) -> AttitudeSample {
        let s = scale_raw_motion(raw, self.gyro_bias_x, self.gyro_bias_y, self.gyro_bias_z);
        self.filter
            .update_imu(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);

        // Gravity in sensor frame directly from the quaternion (unit vector * G).
        let (gx, gy, gz) = self.filter.get_gravity();
        let grav_x = gx * G;
        let grav_y = gy * G;
        let grav_z = gz * G;

        // Velocity estimate from a low-beta orientation filter (gyro-driven,
        // barely affected by linear acceleration).
        self.velocity_filter
            .update_imu(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);
        let (vgx, _vgy, _vgz) = self.velocity_filter.get_gravity();
        let linear_x = s.ax_g * G - vgx * G;
        let dt = self.velocity_filter.inv_sample_freq;
        let mut speed = self.forward_speed + linear_x * dt;
        if fabsf(linear_x) < VELOCITY_DEADBAND_MPS2 {
            let leak = VELOCITY_LEAK_MPS2 * dt;
            if speed > 0.0 {
                speed = if speed > leak { speed - leak } else { 0.0 };
            } else if speed < 0.0 {
                speed = if -speed > leak { speed + leak } else { 0.0 };
            }
        }
        if speed < 0.0 {
            // Forward speed cannot go below zero (sled stopped / rolling back).
            speed = 0.0;
        } else if speed > VELOCITY_MAX_MPS {
            speed = VELOCITY_MAX_MPS;
        }
        self.forward_speed = speed;

        let raw_x = s.ax_g * G;
        let raw_y = s.ay_g * G;
        let raw_z = s.az_g * G;

        AttitudeSample {
            raw_accel_x: raw_x,
            gravity_x: grav_x,
            gravity_y: grav_y,
            gravity_z: grav_z,
            accel_x: raw_x - grav_x,
            accel_y: raw_y - grav_y,
            accel_z: raw_z - grav_z,
            forward_speed: speed,
            brake_accel_x: linear_x,
        }
    }
}
