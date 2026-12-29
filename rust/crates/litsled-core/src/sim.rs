//! Deterministic MPU6050 emulator and sleigh-riding scenario scripts for HIL
//! testing. Samples are injected as raw `ImuSample` counts, so they pass
//! through the exact same scaling, Madgwick fusion, brake detector and LED
//! pipeline as real sensor data.
//!
//! Sensor model: MPU6050 ranges (+-2 g -> 16384 LSB/g, +-250 deg/s -> 131
//! LSB/(deg/s)), 16-bit quantization/clipping, datasheet noise density
//! (accel 400 ug/sqrt(Hz), gyro 0.005 deg/s/sqrt(Hz)) at the 98 Hz DLPF
//! bandwidth, a simple first-order DLPF attenuation for vibration bands, and a
//! small residual gyro bias.

use crate::estimator::{ImuSample, ACCEL_LSB_PER_G, G, GYRO_LSB_PER_DPS};

// Datasheet noise densities times sqrt(1.57 * 98 Hz) effective noise bandwidth.
pub const ACCEL_NOISE_RMS_G: f32 = 0.0050;
pub const GYRO_NOISE_RMS_DPS: f32 = 0.062;

// Small residual bias left after calibration (HIL firmware sets the estimator
// bias to the same values).
pub const GYRO_BIAS_RESIDUAL_X_DPS: f32 = 0.2;
pub const GYRO_BIAS_RESIDUAL_Y_DPS: f32 = -0.15;
pub const GYRO_BIAS_RESIDUAL_Z_DPS: f32 = 0.1;

const PI: f32 = 3.141_592_7;
const HALF_PI: f32 = 1.570_796_3;
const TWO_PI: f32 = 6.283_185_3;
const DEG_TO_RAD: f32 = 0.017_453_3;

// DLPF attenuation factors for sinusoidal vibration bands (1 / sqrt(1+(f/98)^2)).
const ATT_4HZ: f32 = 0.999;
const ATT_13HZ: f32 = 0.991;
const ATT_37HZ: f32 = 0.935;
const ATT_5HZ: f32 = 0.999;
const ATT_17HZ: f32 = 0.985;
const ATT_19HZ: f32 = 0.982;
const ATT_9HZ: f32 = 0.996;
const ATT_11HZ: f32 = 0.994;
const ATT_14HZ: f32 = 0.990;

/// Compact sine approximation (max error ~1.5e-4) without libm.
#[inline(never)]
fn sin_approx(mut x: f32) -> f32 {
    // Reduce to [-pi, pi].
    let k = (x * (1.0 / TWO_PI)) as i32;
    x -= (k as f32) * TWO_PI;
    if x > PI {
        x -= TWO_PI;
    } else if x < -PI {
        x += TWO_PI;
    }
    // Fold to [-pi/2, pi/2].
    let sign = if x > HALF_PI {
        x = PI - x;
        1.0
    } else if x < -HALF_PI {
        x = -PI - x;
        -1.0
    } else {
        1.0
    };
    let x2 = x * x;
    let poly = x * (1.0 + x2 * (-1.0 / 6.0 + x2 * (1.0 / 120.0 + x2 * (-1.0 / 5040.0))));
    sign * poly
}

fn cos_approx(x: f32) -> f32 {
    sin_approx(x + HALF_PI)
}

fn clamp(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

fn smoothstep(u: f32) -> f32 {
    let u = clamp(u, 0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Smoothstep interpolation from `v0` at `t0` to `v1` at `t1` (times in ms),
/// returning (value, rate per second).
fn ramp(t_ms: f32, t0: f32, t1: f32, v0: f32, v1: f32) -> (f32, f32) {
    if t_ms <= t0 {
        return (v0, 0.0);
    }
    if t_ms >= t1 {
        return (v1, 0.0);
    }
    let dur_ms = t1 - t0;
    let u = (t_ms - t0) / dur_ms;
    let s = smoothstep(u);
    let value = v0 + (v1 - v0) * s;
    let rate = (v1 - v0) * (6.0 * u * (1.0 - u)) / (dur_ms / 1000.0);
    (value, rate)
}

#[inline(never)]
fn quantize(value: f32) -> i16 {
    let rounded = if value >= 0.0 { value + 0.5 } else { value - 0.5 };
    if rounded >= 32767.0 {
        32767
    } else if rounded <= -32768.0 {
        -32768
    } else {
        rounded as i16
    }
}

#[derive(Clone, Copy, Debug)]
struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    fn new(seed: u32) -> Self {
        Self {
            state: if seed == 0 { 0x9E37_79B9 } else { seed },
        }
    }

    fn next_u32(&mut self) -> u32 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        x
    }

    /// Uniform in [-1, 1).
    fn next_uniform(&mut self) -> f32 {
        ((self.next_u32() >> 8) as f32) * (2.0 / 16_777_216.0) - 1.0
    }

    /// Approximate unit-variance Gaussian (sum of 4 uniforms, variance 4/3).
    fn next_gaussian(&mut self) -> f32 {
        let sum = self.next_uniform()
            + self.next_uniform()
            + self.next_uniform()
            + self.next_uniform();
        sum * 0.866_025_4
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Kinematics {
    pub pitch_deg: f32,
    pub pitch_rate_dps: f32,
    pub roll_deg: f32,
    pub roll_rate_dps: f32,
    pub yaw_rate_dps: f32,
    /// Body-frame forward linear acceleration in m/s^2.
    pub accel_forward: f32,
    /// Vibration amplitude scale (0..1).
    pub vibration: f32,
    /// Forward-axis bump acceleration in g.
    pub bump_x_g: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScenarioId {
    FlatIdle,
    DownhillMild,
    DownhillSteepUphill,
    SoftBrake,
    HardBrake,
    ThresholdEdge,
    BumpRejection,
    Carve,
    FullRun,
    ReverseMotion,
}

pub const NUM_SCENARIOS: usize = 10;

impl ScenarioId {
    pub const ALL: [ScenarioId; NUM_SCENARIOS] = [
        ScenarioId::FlatIdle,
        ScenarioId::DownhillMild,
        ScenarioId::DownhillSteepUphill,
        ScenarioId::SoftBrake,
        ScenarioId::HardBrake,
        ScenarioId::ThresholdEdge,
        ScenarioId::BumpRejection,
        ScenarioId::Carve,
        ScenarioId::FullRun,
        ScenarioId::ReverseMotion,
    ];

    pub fn from_index(index: usize) -> Option<ScenarioId> {
        if index < NUM_SCENARIOS {
            Some(Self::ALL[index])
        } else {
            None
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            ScenarioId::FlatIdle => "flat_idle",
            ScenarioId::DownhillMild => "downhill_mild",
            ScenarioId::DownhillSteepUphill => "downhill_steep_uphill",
            ScenarioId::SoftBrake => "soft_brake",
            ScenarioId::HardBrake => "hard_brake",
            ScenarioId::ThresholdEdge => "threshold_edge",
            ScenarioId::BumpRejection => "bump_rejection",
            ScenarioId::Carve => "carve",
            ScenarioId::FullRun => "full_run",
            ScenarioId::ReverseMotion => "reverse_motion",
        }
    }

    pub fn duration_ms(self) -> u32 {
        match self {
            ScenarioId::FlatIdle => 5_000,
            ScenarioId::DownhillMild => 8_000,
            ScenarioId::DownhillSteepUphill => 10_000,
            ScenarioId::SoftBrake => 6_000,
            ScenarioId::HardBrake => 6_000,
            ScenarioId::ThresholdEdge => 5_000,
            ScenarioId::BumpRejection => 6_000,
            ScenarioId::Carve => 8_000,
            ScenarioId::FullRun => 20_000,
            ScenarioId::ReverseMotion => 6_000,
        }
    }

    /// Kinematics at scenario time `t_ms`.
    pub fn kinematics(self, t_ms: f32) -> Kinematics {
        let mut k = Kinematics::default();
        match self {
            ScenarioId::FlatIdle => {
                k.vibration = 0.15;
            }
            ScenarioId::DownhillMild => {
                let (pitch, rate) = if t_ms < 1500.0 {
                    ramp(t_ms, 0.0, 1500.0, 0.0, 8.0)
                } else if t_ms < 5000.0 {
                    (8.0, 0.0)
                } else if t_ms < 6500.0 {
                    ramp(t_ms, 5000.0, 6500.0, 8.0, 0.0)
                } else {
                    (0.0, 0.0)
                };
                k.pitch_deg = pitch;
                k.pitch_rate_dps = rate;
                k.vibration = 0.3;
            }
            ScenarioId::DownhillSteepUphill => {
                let (pitch, rate) = if t_ms < 1000.0 {
                    ramp(t_ms, 0.0, 1000.0, 0.0, 25.0)
                } else if t_ms < 4000.0 {
                    (25.0, 0.0)
                } else if t_ms < 5500.0 {
                    ramp(t_ms, 4000.0, 5500.0, 25.0, -30.0)
                } else {
                    (-30.0, 0.0)
                };
                k.pitch_deg = pitch;
                k.pitch_rate_dps = rate;
                k.vibration = 0.35;
            }
            ScenarioId::SoftBrake => {
                k.accel_forward = if (200.0..800.0).contains(&t_ms) {
                    2.0 // forward push to build speed
                } else if (1500.0..2100.0).contains(&t_ms) {
                    -2.2
                } else {
                    0.0
                };
                k.vibration = 0.15;
            }
            ScenarioId::HardBrake => {
                k.accel_forward = if (200.0..800.0).contains(&t_ms) {
                    2.0 // forward push to build speed
                } else if (1500.0..2500.0).contains(&t_ms) {
                    -4.0
                } else {
                    0.0
                };
                k.vibration = 0.15;
            }
            ScenarioId::ThresholdEdge => {
                k.accel_forward = if (200.0..1000.0).contains(&t_ms) {
                    2.5 // forward push so braking is armed for the rest of the test
                } else if (1000.0..1400.0).contains(&t_ms) {
                    -0.8 // above ON threshold: must not trigger
                } else if (1800.0..2200.0).contains(&t_ms) {
                    -0.6 // hysteresis band while IDLE: must not trigger
                } else if (2800.0..2830.0).contains(&t_ms) {
                    -2.5 // brief dip: enters PENDING, then cancelled before 50 ms
                } else if (2830.0..2950.0).contains(&t_ms) {
                    0.5 // strong release
                } else {
                    0.0
                };
                k.vibration = 0.05;
            }
            ScenarioId::BumpRejection => {
                let (pitch, rate) = ramp(t_ms, 0.0, 1000.0, 0.0, 5.0);
                k.pitch_deg = pitch;
                k.pitch_rate_dps = rate;
                k.vibration = 0.4;
                k.bump_x_g = bump_train(t_ms);
            }
            ScenarioId::Carve => {
                let (pitch, prate) = ramp(t_ms, 0.0, 1000.0, 0.0, 15.0);
                k.pitch_deg = pitch;
                k.pitch_rate_dps = prate;
                // Roll swings +12 -> -12 -> +12 between 1000 and 7500 ms.
                let (roll, rrate) = if t_ms < 1000.0 {
                    (0.0, 0.0)
                } else if t_ms < 2000.0 {
                    ramp(t_ms, 1000.0, 2000.0, 0.0, 12.0)
                } else if t_ms < 2500.0 {
                    (12.0, 0.0)
                } else if t_ms < 4000.0 {
                    ramp(t_ms, 2500.0, 4000.0, 12.0, -12.0)
                } else if t_ms < 4500.0 {
                    (-12.0, 0.0)
                } else if t_ms < 6000.0 {
                    ramp(t_ms, 4500.0, 6000.0, -12.0, 12.0)
                } else if t_ms < 6500.0 {
                    (12.0, 0.0)
                } else if t_ms < 7500.0 {
                    ramp(t_ms, 6500.0, 7500.0, 12.0, 0.0)
                } else {
                    (0.0, 0.0)
                };
                k.roll_deg = roll;
                k.roll_rate_dps = rrate;
                k.yaw_rate_dps = if (1000.0..2500.0).contains(&t_ms) {
                    45.0
                } else if (2500.0..4500.0).contains(&t_ms) {
                    -45.0
                } else if (4500.0..6000.0).contains(&t_ms) {
                    45.0
                } else {
                    0.0
                };
                k.vibration = 0.5;
            }
            ScenarioId::FullRun => {
                let (pitch, prate) = if t_ms < 2000.0 {
                    (0.0, 0.0)
                } else if t_ms < 4000.0 {
                    ramp(t_ms, 2000.0, 4000.0, 0.0, 20.0)
                } else if t_ms < 8500.0 {
                    (20.0, 0.0)
                } else if t_ms < 10500.0 {
                    ramp(t_ms, 8500.0, 10500.0, 20.0, -15.0)
                } else if t_ms < 12000.0 {
                    (-15.0, 0.0)
                } else if t_ms < 13500.0 {
                    ramp(t_ms, 12000.0, 13500.0, -15.0, 0.0)
                } else {
                    (0.0, 0.0)
                };
                k.pitch_deg = pitch;
                k.pitch_rate_dps = prate;
                k.accel_forward = if (1000.0..2000.0).contains(&t_ms) {
                    2.5 // push-off: builds enough forward speed for later braking
                } else if (7000.0..7800.0).contains(&t_ms) {
                    -3.0
                } else {
                    0.0
                };
                k.vibration = if t_ms < 2000.0 {
                    0.15
                } else if t_ms < 4000.0 {
                    0.15 + 0.55 * smoothstep((t_ms - 2000.0) / 2000.0)
                } else if t_ms < 8500.0 {
                    0.7
                } else if t_ms < 10500.0 {
                    0.7 - 0.5 * smoothstep((t_ms - 8500.0) / 2000.0)
                } else {
                    0.2
                };
            }
            ScenarioId::ReverseMotion => {
                // Negative forward acceleration builds backward speed and keeps
                // producing the deceleration pattern that used to trigger a
                // false brake light. With the forward gate it must stay IDLE.
                k.accel_forward = if (200.0..1000.0).contains(&t_ms) {
                    -2.0
                } else if (1800.0..2300.0).contains(&t_ms) {
                    -1.5
                } else {
                    0.0
                };
                k.vibration = 0.2;
            }
        }
        k
    }
}

/// Short forward-axis bumps (1-2 samples at 500 Hz so the median filter
/// rejects them), alternating sign every 700 ms.
fn bump_train(t_ms: f32) -> f32 {
    if t_ms < 800.0 {
        return 0.0;
    }
    let rel = t_ms - 800.0;
    let period = 700.0;
    let idx = (rel / period) as i32;
    let in_phase = rel - (idx as f32) * period;
    if in_phase < 3.0 {
        let amp = if idx % 2 == 0 { 1.2 } else { -1.3 };
        amp * (1.0 - in_phase / 3.0)
    } else {
        0.0
    }
}

/// Stateful scenario player: advances simulated time and generates raw
/// MPU6050 samples.
#[derive(Clone, Debug)]
pub struct Player {
    scenario: ScenarioId,
    time_ms: f32,
    rng: XorShift32,
    seed: u32,
}

impl Player {
    pub fn new(scenario: ScenarioId, seed: u32) -> Self {
        Self {
            scenario,
            time_ms: 0.0,
            rng: XorShift32::new(seed),
            seed,
        }
    }

    pub fn scenario(&self) -> ScenarioId {
        self.scenario
    }

    pub fn time_ms(&self) -> f32 {
        self.time_ms
    }

    pub fn is_done(&self) -> bool {
        self.time_ms >= self.scenario.duration_ms() as f32
    }

    pub fn reset(&mut self) {
        self.time_ms = 0.0;
        self.rng = XorShift32::new(self.seed);
    }

    pub fn switch(&mut self, scenario: ScenarioId, seed: u32) {
        self.scenario = scenario;
        self.seed = seed;
        self.reset();
    }

    /// Generate the next raw sensor sample and advance simulated time by `dt_s`.
    pub fn next_sample(&mut self, dt_s: f32) -> ImuSample {
        let t_ms = self.time_ms;
        let t_s = t_ms / 1000.0;
        let k = self.scenario.kinematics(t_ms);

        let pitch_rad = k.pitch_deg * DEG_TO_RAD;
        let roll_rad = k.roll_deg * DEG_TO_RAD;
        let sinp = sin_approx(pitch_rad);
        let cosp = cos_approx(pitch_rad);
        let sinr = sin_approx(roll_rad);
        let cosr = cos_approx(roll_rad);

        // Gravity components in the sensor frame (same convention as firmware)
        // plus forward linear acceleration / bumps along the sled axis.
        let mut ax = -sinp * G + k.accel_forward + k.bump_x_g * G;
        let mut ay = sinr * cosp * G;
        let mut az = cosr * cosp * G;

        // Vibration bands (DLPF attenuation baked into the constants).
        let v = k.vibration;
        let w = TWO_PI * t_s;
        ax += v
            * (0.22 * ATT_4HZ * sin_approx(4.0 * w)
                + 0.10 * ATT_13HZ * sin_approx(13.0 * w + 1.1)
                + 0.04 * ATT_37HZ * sin_approx(37.0 * w + 2.3));
        ay += v
            * (0.18 * ATT_5HZ * sin_approx(5.0 * w + 0.7)
                + 0.08 * ATT_17HZ * sin_approx(17.0 * w + 0.2)
                + 0.03 * ATT_37HZ * sin_approx(41.0 * w + 1.9));
        az += v
            * (0.15 * ATT_7HZ * sin_approx(6.0 * w + 1.3)
                + 0.07 * ATT_19HZ * sin_approx(19.0 * w + 2.1));

        // Sensor noise (Gaussian, g units for accel; deg/s for gyro).
        let ax_g = ax / G + self.rng.next_gaussian() * ACCEL_NOISE_RMS_G;
        let ay_g = ay / G + self.rng.next_gaussian() * ACCEL_NOISE_RMS_G;
        let az_g = az / G + self.rng.next_gaussian() * ACCEL_NOISE_RMS_G;

        let gx_dps = k.roll_rate_dps
            + GYRO_BIAS_RESIDUAL_X_DPS
            + v * 0.6 * ATT_9HZ * sin_approx(9.0 * w + 0.4)
            + self.rng.next_gaussian() * GYRO_NOISE_RMS_DPS;
        let gy_dps = k.pitch_rate_dps
            + GYRO_BIAS_RESIDUAL_Y_DPS
            + v * 0.5 * ATT_11HZ * sin_approx(11.0 * w + 1.7)
            + self.rng.next_gaussian() * GYRO_NOISE_RMS_DPS;
        let gz_dps = k.yaw_rate_dps
            + GYRO_BIAS_RESIDUAL_Z_DPS
            + v * 0.4 * ATT_14HZ * sin_approx(14.0 * w + 2.9)
            + self.rng.next_gaussian() * GYRO_NOISE_RMS_DPS;

        self.time_ms += dt_s * 1000.0;

        ImuSample {
            ax: quantize(ax_g * ACCEL_LSB_PER_G),
            ay: quantize(ay_g * ACCEL_LSB_PER_G),
            az: quantize(az_g * ACCEL_LSB_PER_G),
            gx: quantize(gx_dps * GYRO_LSB_PER_DPS),
            gy: quantize(gy_dps * GYRO_LSB_PER_DPS),
            gz: quantize(gz_dps * GYRO_LSB_PER_DPS),
        }
    }
}

const ATT_7HZ: f32 = 0.997;
