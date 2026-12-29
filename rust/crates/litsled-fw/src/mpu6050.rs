//! Minimal MPU6050 driver matching the register setup of the C++ firmware
//! (ElectronicCats MPU6050 library): PLL clock, +-250 deg/s, +-2g, 500 Hz
//! sample rate, 98 Hz DLPF, 14-byte burst read.

use embedded_hal::i2c::I2c;
use litsled_core::estimator::ImuSample;

pub const ADDRESS: u8 = 0x68;

const REG_SMPLRT_DIV: u8 = 0x19;
const REG_CONFIG: u8 = 0x1A;
const REG_GYRO_CONFIG: u8 = 0x1B;
const REG_ACCEL_CONFIG: u8 = 0x1C;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
const REG_PWR_MGMT_1: u8 = 0x6B;
const REG_WHO_AM_I: u8 = 0x75;

const DLPF_BW_98: u8 = 0x02;

pub struct Mpu6050<I2C> {
    i2c: I2C,
}

impl<I2C> Mpu6050<I2C>
where
    I2C: I2c,
{
    pub fn new(i2c: I2C) -> Self {
        Self { i2c }
    }

    /// Mirrors `MPU6050::initialize()`: PLL with X gyro clock source, +-250
    /// deg/s full scale, +-2g full scale, device awake.
    pub fn initialize(&mut self) -> Result<(), I2C::Error> {
        self.write_reg(REG_PWR_MGMT_1, 0x01)?;
        self.write_reg(REG_GYRO_CONFIG, 0x00)?;
        self.write_reg(REG_ACCEL_CONFIG, 0x00)?;
        Ok(())
    }

    /// Sample rate divider and digital low-pass filter configuration.
    pub fn configure(&mut self) -> Result<(), I2C::Error> {
        self.write_reg(REG_SMPLRT_DIV, 0x01)?; // 1 kHz / (1 + 1) = 500 Hz
        self.write_reg(REG_CONFIG, DLPF_BW_98)?;
        Ok(())
    }

    /// Mirrors ElectronicCats `MPU6050::testConnection()`: WHO_AM_I bits 6:1
    /// must be 0x34 (MPU6050), 0x0C (clone, e.g. raw 0x98) or 0x3A.
    pub fn test_connection(&mut self) -> Result<bool, I2C::Error> {
        self.i2c.write(ADDRESS, &[REG_WHO_AM_I])?;
        let mut id = [0u8; 1];
        self.i2c.read(ADDRESS, &mut id)?;
        let device_id = (id[0] >> 1) & 0x3F;
        Ok(matches!(device_id, 0x34 | 0x0C | 0x3A))
    }

    /// Burst-read accelerometer and gyroscope raw counts (temperature skipped).
    pub fn read_motion(&mut self) -> Result<ImuSample, I2C::Error> {
        let mut buf = [0u8; 14];
        self.i2c
            .write_read(ADDRESS, &[REG_ACCEL_XOUT_H], &mut buf)?;
        Ok(ImuSample {
            ax: i16::from_be_bytes([buf[0], buf[1]]),
            ay: i16::from_be_bytes([buf[2], buf[3]]),
            az: i16::from_be_bytes([buf[4], buf[5]]),
            // buf[6..8] = temperature
            gx: i16::from_be_bytes([buf[8], buf[9]]),
            gy: i16::from_be_bytes([buf[10], buf[11]]),
            gz: i16::from_be_bytes([buf[12], buf[13]]),
        })
    }

    pub fn probe(&mut self, address: u8) -> bool {
        self.i2c.write(address, &[]).is_ok()
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), I2C::Error> {
        self.i2c.write(ADDRESS, &[reg, value])
    }
}
