//! Calibration storage and math, byte-compatible with the C++ firmware's
//! 22-byte little-endian EEPROM layout (`src/logic/calibration.h`).
//!
//! Layout:
//!   0..1   magic (u16, 0xCA1C)
//!   2..5   gyroBiasX (f32 LE)
//!   6..9   gyroBiasY (f32 LE)
//!   10..13 gyroBiasZ (f32 LE)
//!   14..15 accelOffsetX (i16 LE)
//!   16..17 accelOffsetY (i16 LE)
//!   18..19 accelOffsetZ (i16 LE)
//!   20..21 checksum (u16 LE, sum of bytes 0..19)

pub const EEPROM_MAGIC: u16 = 0xCA1C;
pub const DATA_SIZE: usize = 22;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CalibrationData {
    pub magic: u16,
    pub gyro_bias_x: f32,
    pub gyro_bias_y: f32,
    pub gyro_bias_z: f32,
    pub accel_offset_x: i16,
    pub accel_offset_y: i16,
    pub accel_offset_z: i16,
    pub checksum: u16,
}

impl Default for CalibrationData {
    fn default() -> Self {
        Self {
            magic: EEPROM_MAGIC,
            gyro_bias_x: 0.0,
            gyro_bias_y: 0.0,
            gyro_bias_z: 0.0,
            accel_offset_x: 0,
            accel_offset_y: 0,
            accel_offset_z: 0,
            checksum: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeStatus {
    Ok,
    BadMagic,
    BadChecksum,
}

pub fn checksum_of(bytes: &[u8; DATA_SIZE]) -> u16 {
    let mut sum: u16 = 0;
    for &byte in &bytes[..DATA_SIZE - 2] {
        sum = sum.wrapping_add(byte as u16);
    }
    sum
}

pub fn serialize(cal: &CalibrationData) -> [u8; DATA_SIZE] {
    let mut out = [0u8; DATA_SIZE];
    out[0..2].copy_from_slice(&cal.magic.to_le_bytes());
    out[2..6].copy_from_slice(&cal.gyro_bias_x.to_bits().to_le_bytes());
    out[6..10].copy_from_slice(&cal.gyro_bias_y.to_bits().to_le_bytes());
    out[10..14].copy_from_slice(&cal.gyro_bias_z.to_bits().to_le_bytes());
    out[14..16].copy_from_slice(&(cal.accel_offset_x as u16).to_le_bytes());
    out[16..18].copy_from_slice(&(cal.accel_offset_y as u16).to_le_bytes());
    out[18..20].copy_from_slice(&(cal.accel_offset_z as u16).to_le_bytes());
    let checksum = checksum_of(&out);
    out[20..22].copy_from_slice(&checksum.to_le_bytes());
    out
}

pub fn deserialize(bytes: &[u8; DATA_SIZE]) -> Result<CalibrationData, DecodeStatus> {
    let magic = u16::from_le_bytes([bytes[0], bytes[1]]);
    if magic != EEPROM_MAGIC {
        return Err(DecodeStatus::BadMagic);
    }

    let gyro_bias_x = f32::from_bits(u32::from_le_bytes([
        bytes[2], bytes[3], bytes[4], bytes[5],
    ]));
    let gyro_bias_y = f32::from_bits(u32::from_le_bytes([
        bytes[6], bytes[7], bytes[8], bytes[9],
    ]));
    let gyro_bias_z = f32::from_bits(u32::from_le_bytes([
        bytes[10], bytes[11], bytes[12], bytes[13],
    ]));
    let accel_offset_x = i16::from_le_bytes([bytes[14], bytes[15]]);
    let accel_offset_y = i16::from_le_bytes([bytes[16], bytes[17]]);
    let accel_offset_z = i16::from_le_bytes([bytes[18], bytes[19]]);
    let checksum = u16::from_le_bytes([bytes[20], bytes[21]]);

    if checksum != checksum_of(bytes) {
        return Err(DecodeStatus::BadChecksum);
    }

    Ok(CalibrationData {
        magic,
        gyro_bias_x,
        gyro_bias_y,
        gyro_bias_z,
        accel_offset_x,
        accel_offset_y,
        accel_offset_z,
        checksum,
    })
}

/// Calibration math from accumulated raw sample sums (matches original integer
/// division/truncation order).
pub fn gyro_bias_from_sum(sum: i32, samples: i32) -> f32 {
    ((sum / samples) as f32) / 131.0
}

pub fn accel_offset_x_from_sum(sum: i32, samples: i32) -> i16 {
    (-(sum / samples) / 8) as i16
}

pub fn accel_offset_y_from_sum(sum: i32, samples: i32) -> i16 {
    (-(sum / samples) / 8) as i16
}

pub fn accel_offset_z_from_sum(sum: i32, samples: i32) -> i16 {
    ((16384 - (sum / samples)) / 8) as i16
}
