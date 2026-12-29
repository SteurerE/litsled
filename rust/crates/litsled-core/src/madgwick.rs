//! Madgwick IMU filter (software sensor fusion), ported from `src/logic/madgwick.h`.

use crate::math::{asinf, atan2f, copysignf, fabsf, sqrtf};

pub const BETA: f32 = 1.0; // Higher beta = faster convergence, more noise
pub const DEG_TO_RAD: f32 = 0.0174533;
pub const RAD_TO_DEG: f32 = 57.29578;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MadgwickFilter {
    pub q0: f32,
    pub q1: f32,
    pub q2: f32,
    pub q3: f32,
    pub inv_sample_freq: f32,
    pub beta: f32,
}

impl Default for MadgwickFilter {
    fn default() -> Self {
        Self {
            q0: 1.0,
            q1: 0.0,
            q2: 0.0,
            q3: 0.0,
            inv_sample_freq: 0.01,
            beta: BETA,
        }
    }
}

impl MadgwickFilter {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn begin(&mut self, freq: f32) {
        self.inv_sample_freq = 1.0 / freq;
    }

    pub fn set_delta_time(&mut self, dt: f32) {
        self.inv_sample_freq = dt;
    }

    pub fn reset(&mut self) {
        self.q0 = 1.0;
        self.q1 = 0.0;
        self.q2 = 0.0;
        self.q3 = 0.0;
    }

    pub fn update_imu(
        &mut self,
        gx_in: f32,
        gy_in: f32,
        gz_in: f32,
        ax_in: f32,
        ay_in: f32,
        az_in: f32,
    ) {
        // Convert gyro from degrees/s to radians/s
        let gx = gx_in * DEG_TO_RAD;
        let gy = gy_in * DEG_TO_RAD;
        let gz = gz_in * DEG_TO_RAD;
        let mut ax = ax_in;
        let mut ay = ay_in;
        let mut az = az_in;

        let q0 = self.q0;
        let q1 = self.q1;
        let q2 = self.q2;
        let q3 = self.q3;

        // Rate of change of quaternion from gyroscope
        let mut q_dot1 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
        let mut q_dot2 = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
        let mut q_dot3 = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
        let mut q_dot4 = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

        // Compute feedback only if accelerometer measurement valid
        if !((ax == 0.0) && (ay == 0.0) && (az == 0.0)) {
            // Normalize accelerometer
            let recip_norm = 1.0 / sqrtf(ax * ax + ay * ay + az * az);
            ax *= recip_norm;
            ay *= recip_norm;
            az *= recip_norm;

            // Auxiliary variables
            let _2q0 = 2.0 * q0;
            let _2q1 = 2.0 * q1;
            let _2q2 = 2.0 * q2;
            let _2q3 = 2.0 * q3;
            let _4q0 = 4.0 * q0;
            let _4q1 = 4.0 * q1;
            let _4q2 = 4.0 * q2;
            let _8q1 = 8.0 * q1;
            let _8q2 = 8.0 * q2;
            let q0q0 = q0 * q0;
            let q1q1 = q1 * q1;
            let q2q2 = q2 * q2;
            let q3q3 = q3 * q3;

            // Gradient descent corrective step
            let mut s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            let mut s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1
                + _8q1 * q1q1
                + _8q1 * q2q2
                + _4q1 * az;
            let mut s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2
                + _8q2 * q1q1
                + _8q2 * q2q2
                + _4q2 * az;
            let mut s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay;

            // Skip the feedback step when the gradient is exactly zero
            // (perfectly level noiseless measurement at identity orientation):
            // normalizing a zero vector would produce 0 * inf = NaN.
            let s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
            if s_norm_sq > 0.0 {
                let recip_norm = 1.0 / sqrtf(s_norm_sq);
                s0 *= recip_norm;
                s1 *= recip_norm;
                s2 *= recip_norm;
                s3 *= recip_norm;

                // Apply feedback step
                q_dot1 -= self.beta * s0;
                q_dot2 -= self.beta * s1;
                q_dot3 -= self.beta * s2;
                q_dot4 -= self.beta * s3;
            }
        }

        // Integrate rate of change using actual delta time
        let q0 = q0 + q_dot1 * self.inv_sample_freq;
        let q1 = q1 + q_dot2 * self.inv_sample_freq;
        let q2 = q2 + q_dot3 * self.inv_sample_freq;
        let q3 = q3 + q_dot4 * self.inv_sample_freq;

        // Normalize quaternion
        let recip_norm = 1.0 / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        self.q0 = q0 * recip_norm;
        self.q1 = q1 * recip_norm;
        self.q2 = q2 * recip_norm;
        self.q3 = q3 * recip_norm;
    }

    pub fn get_roll(&self) -> f32 {
        atan2f(
            2.0 * (self.q0 * self.q1 + self.q2 * self.q3),
            1.0 - 2.0 * (self.q1 * self.q1 + self.q2 * self.q2),
        ) * RAD_TO_DEG
    }

    pub fn get_pitch(&self) -> f32 {
        let sinp = 2.0 * (self.q0 * self.q2 - self.q3 * self.q1);
        if fabsf(sinp) >= 1.0 {
            copysignf(90.0, sinp)
        } else {
            asinf(sinp) * RAD_TO_DEG
        }
    }

    pub fn get_yaw(&self) -> f32 {
        atan2f(
            2.0 * (self.q0 * self.q3 + self.q1 * self.q2),
            1.0 - 2.0 * (self.q2 * self.q2 + self.q3 * self.q3),
        ) * RAD_TO_DEG
    }

    /// Gravity vector in sensor frame (unit vector), directly from quaternion.
    pub fn get_gravity(&self) -> (f32, f32, f32) {
        let gx = 2.0 * (self.q1 * self.q3 - self.q0 * self.q2);
        let gy = 2.0 * (self.q0 * self.q1 + self.q2 * self.q3);
        let gz = self.q0 * self.q0 - self.q1 * self.q1 - self.q2 * self.q2 + self.q3 * self.q3;
        (gx, gy, gz)
    }
}
