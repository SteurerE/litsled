#include <stdint.h>

#include "logic/calibration.h"
#include "test_framework.h"

TEST_CASE(calibration_checksum_and_golden_serialization) {
    calibration::CalibrationData cal;
    cal.magic = calibration::EEPROM_MAGIC;
    cal.gyroBiasX = 1.5f;     // 0x3FC00000 -> LE 00 00 C0 3F
    cal.gyroBiasY = -2.25f;   // 0xC0100000 -> LE 00 00 10 C0
    cal.gyroBiasZ = 0.0f;     // 0x00000000
    cal.accelOffsetX = -10;   // 0xFFF6 -> LE F6 FF
    cal.accelOffsetY = 20;    // 0x0014 -> LE 14 00
    cal.accelOffsetZ = -77;   // 0xFFB3 -> LE B3 FF
    cal.checksum = 0;

    uint8_t bytes[calibration::DATA_SIZE];
    calibration::serialize(cal, bytes);

    const uint8_t expected[calibration::DATA_SIZE] = {
        0x1C, 0xCA,              // magic 0xCA1C
        0x00, 0x00, 0xC0, 0x3F,  // gyroBiasX = 1.5f
        0x00, 0x00, 0x10, 0xC0,  // gyroBiasY = -2.25f
        0x00, 0x00, 0x00, 0x00,  // gyroBiasZ = 0.0f
        0xF6, 0xFF,              // accelOffsetX = -10
        0x14, 0x00,              // accelOffsetY = 20
        0xB3, 0xFF,              // accelOffsetZ = -77
        0x70, 0x06,              // checksum = 1648 = 0x0670
    };
    for (size_t i = 0; i < calibration::DATA_SIZE; i++) {
        CHECK_EQ((int)bytes[i], (int)expected[i]);
    }
    CHECK_EQ((int)calibration::checksumOf(bytes), 1648);
    CHECK_EQ((int)calibration::detail::getU16(bytes + 20), 0x0670);

    calibration::CalibrationData decoded{};
    CHECK_EQ(calibration::deserialize(bytes, decoded), calibration::DecodeStatus::OK);
    CHECK_NEAR(decoded.gyroBiasX, 1.5f, 0.0f);
    CHECK_NEAR(decoded.gyroBiasY, -2.25f, 0.0f);
    CHECK_NEAR(decoded.gyroBiasZ, 0.0f, 0.0f);
    CHECK_EQ(decoded.accelOffsetX, -10);
    CHECK_EQ(decoded.accelOffsetY, 20);
    CHECK_EQ(decoded.accelOffsetZ, -77);
    CHECK_EQ((int)decoded.checksum, 0x0670);
}

TEST_CASE(calibration_rejects_invalid_magic_and_checksum) {
    calibration::CalibrationData cal;
    cal.magic = calibration::EEPROM_MAGIC;
    cal.gyroBiasX = -0.125f;
    cal.gyroBiasY = 3.25f;
    cal.gyroBiasZ = -7.5f;
    cal.accelOffsetX = 1234;
    cal.accelOffsetY = -1234;
    cal.accelOffsetZ = -2048;
    cal.checksum = 0;

    uint8_t bytes[calibration::DATA_SIZE];
    calibration::serialize(cal, bytes);

    // Wrong magic (erased EEPROM is all 0xFF).
    uint8_t badMagic[calibration::DATA_SIZE];
    for (size_t i = 0; i < calibration::DATA_SIZE; i++) badMagic[i] = 0xFF;
    calibration::CalibrationData out{};
    CHECK_EQ(calibration::deserialize(badMagic, out), calibration::DecodeStatus::BAD_MAGIC);

    // Corrupted payload with valid magic -> checksum mismatch.
    uint8_t badSum[calibration::DATA_SIZE];
    for (size_t i = 0; i < calibration::DATA_SIZE; i++) badSum[i] = bytes[i];
    badSum[2] ^= 0x01;
    CHECK_EQ(calibration::deserialize(badSum, out), calibration::DecodeStatus::BAD_CHECKSUM);

    // Corrupted checksum -> mismatch.
    uint8_t badSumField[calibration::DATA_SIZE];
    for (size_t i = 0; i < calibration::DATA_SIZE; i++) badSumField[i] = bytes[i];
    badSumField[20] ^= 0x01;
    CHECK_EQ(calibration::deserialize(badSumField, out),
             calibration::DecodeStatus::BAD_CHECKSUM);
}

TEST_CASE(calibration_roundtrip_with_extreme_values) {
    calibration::CalibrationData cal;
    cal.magic = calibration::EEPROM_MAGIC;
    cal.gyroBiasX = -0.001f;
    cal.gyroBiasY = 45.125f;
    cal.gyroBiasZ = -120.875f;
    cal.accelOffsetX = INT16_MIN;
    cal.accelOffsetY = INT16_MAX;
    cal.accelOffsetZ = 0;
    cal.checksum = 0;

    uint8_t bytes[calibration::DATA_SIZE];
    calibration::serialize(cal, bytes);

    calibration::CalibrationData decoded{};
    CHECK_EQ(calibration::deserialize(bytes, decoded), calibration::DecodeStatus::OK);
    CHECK_NEAR(decoded.gyroBiasX, cal.gyroBiasX, 0.0f);
    CHECK_NEAR(decoded.gyroBiasY, cal.gyroBiasY, 0.0f);
    CHECK_NEAR(decoded.gyroBiasZ, cal.gyroBiasZ, 0.0f);
    CHECK_EQ(decoded.accelOffsetX, INT16_MIN);
    CHECK_EQ(decoded.accelOffsetY, INT16_MAX);
    CHECK_EQ(decoded.accelOffsetZ, 0);
}

TEST_CASE(calibration_math_matches_integer_division_semantics) {
    // gyro bias: (sum / samples) integer-truncated, then / 131.0f
    CHECK_NEAR(calibration::gyroBiasFromSum(26200, 200), 1.0f, 0.0f);
    CHECK_NEAR(calibration::gyroBiasFromSum(-26200, 200), -1.0f, 0.0f);
    CHECK_NEAR(calibration::gyroBiasFromSum(26299, 200), 1.0f, 0.0f);  // 131.495 -> 131
    CHECK_NEAR(calibration::gyroBiasFromSum(-26299, 200), -1.0f, 0.0f);
    CHECK_NEAR(calibration::gyroBiasFromSum(0, 200), 0.0f, 0.0f);

    // accel offsets: X/Y = -(sum / samples) / 8, Z = (16384 - sum/samples) / 8
    // (all integer arithmetic, truncating toward zero)
    CHECK_EQ(calibration::accelOffsetXFromSum(200 * 80, 200), -10);
    CHECK_EQ(calibration::accelOffsetYFromSum(200 * -160, 200), 20);
    CHECK_EQ(calibration::accelOffsetZFromSum(200 * 17000, 200), -77);
    CHECK_EQ(calibration::accelOffsetZFromSum(200 * 16384, 200), 0);

    // Truncation: 205/200 = 1 -> -1/8 = 0; 1601/200 = 8 -> -8/8 = -1.
    CHECK_EQ(calibration::accelOffsetXFromSum(205, 200), 0);
    CHECK_EQ(calibration::accelOffsetXFromSum(-1601, 200), 1);
    CHECK_EQ(calibration::accelOffsetZFromSum(200 * 16384 + 1600, 200), -1);  // (16384-16392)/8
}
