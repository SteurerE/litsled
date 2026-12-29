use litsled_core::calibration::*;

#[test]
fn checksum_and_golden_serialization() {
    let cal = CalibrationData {
        magic: EEPROM_MAGIC,
        gyro_bias_x: 1.5,
        gyro_bias_y: -2.25,
        gyro_bias_z: 0.0,
        accel_offset_x: -10,
        accel_offset_y: 20,
        accel_offset_z: -77,
        checksum: 0,
    };

    let bytes = serialize(&cal);
    let expected: [u8; DATA_SIZE] = [
        0x1C, 0xCA, // magic 0xCA1C
        0x00, 0x00, 0xC0, 0x3F, // gyroBiasX = 1.5f
        0x00, 0x00, 0x10, 0xC0, // gyroBiasY = -2.25f
        0x00, 0x00, 0x00, 0x00, // gyroBiasZ = 0.0f
        0xF6, 0xFF, // accelOffsetX = -10
        0x14, 0x00, // accelOffsetY = 20
        0xB3, 0xFF, // accelOffsetZ = -77
        0x70, 0x06, // checksum = 1648 = 0x0670
    ];
    assert_eq!(bytes, expected);
    assert_eq!(checksum_of(&bytes), 1648);

    let decoded = deserialize(&bytes).expect("decode");
    assert_eq!(decoded.gyro_bias_x, 1.5);
    assert_eq!(decoded.gyro_bias_y, -2.25);
    assert_eq!(decoded.gyro_bias_z, 0.0);
    assert_eq!(decoded.accel_offset_x, -10);
    assert_eq!(decoded.accel_offset_y, 20);
    assert_eq!(decoded.accel_offset_z, -77);
    assert_eq!(decoded.checksum, 0x0670);
}

#[test]
fn rejects_invalid_magic_and_checksum() {
    let cal = CalibrationData {
        magic: EEPROM_MAGIC,
        gyro_bias_x: -0.125,
        gyro_bias_y: 3.25,
        gyro_bias_z: -7.5,
        accel_offset_x: 1234,
        accel_offset_y: -1234,
        accel_offset_z: -2048,
        checksum: 0,
    };
    let bytes = serialize(&cal);

    let erased = [0xFFu8; DATA_SIZE];
    assert_eq!(deserialize(&erased), Err(DecodeStatus::BadMagic));

    let mut bad_sum = bytes;
    bad_sum[2] ^= 0x01;
    assert_eq!(deserialize(&bad_sum), Err(DecodeStatus::BadChecksum));

    let mut bad_sum_field = bytes;
    bad_sum_field[20] ^= 0x01;
    assert_eq!(deserialize(&bad_sum_field), Err(DecodeStatus::BadChecksum));
}

#[test]
fn roundtrip_with_extreme_values() {
    let cal = CalibrationData {
        magic: EEPROM_MAGIC,
        gyro_bias_x: -0.001,
        gyro_bias_y: 45.125,
        gyro_bias_z: -120.875,
        accel_offset_x: i16::MIN,
        accel_offset_y: i16::MAX,
        accel_offset_z: 0,
        checksum: 0,
    };
    let bytes = serialize(&cal);
    let decoded = deserialize(&bytes).expect("decode");
    assert_eq!(decoded.gyro_bias_x, cal.gyro_bias_x);
    assert_eq!(decoded.gyro_bias_y, cal.gyro_bias_y);
    assert_eq!(decoded.gyro_bias_z, cal.gyro_bias_z);
    assert_eq!(decoded.accel_offset_x, i16::MIN);
    assert_eq!(decoded.accel_offset_y, i16::MAX);
    assert_eq!(decoded.accel_offset_z, 0);
}

#[test]
fn math_matches_integer_division_semantics() {
    assert_eq!(gyro_bias_from_sum(26200, 200), 1.0);
    assert_eq!(gyro_bias_from_sum(-26200, 200), -1.0);
    assert_eq!(gyro_bias_from_sum(26299, 200), 1.0);
    assert_eq!(gyro_bias_from_sum(-26299, 200), -1.0);
    assert_eq!(gyro_bias_from_sum(0, 200), 0.0);

    assert_eq!(accel_offset_x_from_sum(200 * 80, 200), -10);
    assert_eq!(accel_offset_y_from_sum(200 * -160, 200), 20);
    assert_eq!(accel_offset_z_from_sum(200 * 17000, 200), -77);
    assert_eq!(accel_offset_z_from_sum(200 * 16384, 200), 0);

    assert_eq!(accel_offset_x_from_sum(205, 200), 0);
    assert_eq!(accel_offset_x_from_sum(-1601, 200), 1);
    assert_eq!(accel_offset_z_from_sum(200 * 16384 + 1600, 200), -1);
}
