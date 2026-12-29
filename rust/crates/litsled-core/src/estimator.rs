//! IMU state estimation: raw MPU6050 counts -> scaled motion -> Madgwick
//! orientation -> gravity compensation -> linear acceleration.
//! Ported from `src/logic/state_estimator.h`.
//!
//! Gravity compensation uses the quaternion-derived gravity vector directly,
//! avoiding sin/cos in the 500 Hz hot path (math is identical to the angle
//! formula). Angles are computed on demand via `pitch()` / `roll()`.

use crate::madgwick::MadgwickFilter;

pub const G: f32 = 9.81; // m/s^2
pub const PI: f32 = 3.14159265358979323846;
pub const ACCEL_LSB_PER_G: f32 = 16384.0; // +-2g range
pub const GYRO_LSB_PER_DPS: f32 = 131.0; // +-250 deg/s range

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

#[derive(Clone, Copy, Debug, Default)]
pub struct StateEstimator {
    pub filter: MadgwickFilter,
    pub gyro_bias_x: f32,
    pub gyro_bias_y: f32,
    pub gyro_bias_z: f32,
}

impl StateEstimator {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn begin(&mut self, sample_rate_hz: f32) {
        self.filter.begin(sample_rate_hz);
    }

    pub fn set_delta_time(&mut self, dt: f32) {
        self.filter.set_delta_time(dt);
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
        }
    }
}
