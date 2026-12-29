#pragma once

// Hardware-independent calibration storage and math.
// The 22-byte layout matches the AVR in-memory struct layout previously
// stored through EEPROM.get/put (little-endian, no padding):
//   0..1   magic (u16)
//   2..5   gyroBiasX (f32)
//   6..9   gyroBiasY (f32)
//   10..13 gyroBiasZ (f32)
//   14..15 accelOffsetX (i16)
//   16..17 accelOffsetY (i16)
//   18..19 accelOffsetZ (i16)
//   20..21 checksum (u16, sum of bytes 0..19)

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace calibration {

constexpr uint16_t EEPROM_MAGIC = 0xCA1C;
constexpr size_t DATA_SIZE = 22;

struct CalibrationData {
    uint16_t magic;
    float gyroBiasX;
    float gyroBiasY;
    float gyroBiasZ;
    int16_t accelOffsetX;
    int16_t accelOffsetY;
    int16_t accelOffsetZ;
    uint16_t checksum;
};

enum class DecodeStatus : uint8_t {
    OK,
    BAD_MAGIC,
    BAD_CHECKSUM,
};

namespace detail {

inline void putU16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

inline uint16_t getU16(const uint8_t* p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

inline void putU32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

inline uint32_t getU32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

inline void putF32(uint8_t* p, float f) {
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    putU32(p, bits);
}

inline float getF32(const uint8_t* p) {
    const uint32_t bits = getU32(p);
    float f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

}  // namespace detail

inline uint16_t checksumOf(const uint8_t bytes[DATA_SIZE]) {
    uint16_t sum = 0;
    for (size_t i = 0; i < DATA_SIZE - 2; i++) {
        sum = (uint16_t)(sum + bytes[i]);
    }
    return sum;
}

inline void serialize(const CalibrationData& cal, uint8_t out[DATA_SIZE]) {
    detail::putU16(out + 0, cal.magic);
    detail::putF32(out + 2, cal.gyroBiasX);
    detail::putF32(out + 6, cal.gyroBiasY);
    detail::putF32(out + 10, cal.gyroBiasZ);
    detail::putU16(out + 14, (uint16_t)cal.accelOffsetX);
    detail::putU16(out + 16, (uint16_t)cal.accelOffsetY);
    detail::putU16(out + 18, (uint16_t)cal.accelOffsetZ);
    detail::putU16(out + 20, checksumOf(out));
}

inline DecodeStatus deserialize(const uint8_t in[DATA_SIZE], CalibrationData& out) {
    out.magic = detail::getU16(in + 0);
    if (out.magic != EEPROM_MAGIC) {
        return DecodeStatus::BAD_MAGIC;
    }
    out.gyroBiasX = detail::getF32(in + 2);
    out.gyroBiasY = detail::getF32(in + 6);
    out.gyroBiasZ = detail::getF32(in + 10);
    out.accelOffsetX = (int16_t)detail::getU16(in + 14);
    out.accelOffsetY = (int16_t)detail::getU16(in + 16);
    out.accelOffsetZ = (int16_t)detail::getU16(in + 18);
    out.checksum = detail::getU16(in + 20);
    if (out.checksum != checksumOf(in)) {
        return DecodeStatus::BAD_CHECKSUM;
    }
    return DecodeStatus::OK;
}

// Calibration math from accumulated raw sample sums (matches original integer
// division/truncation order).
inline float gyroBiasFromSum(int32_t sum, int32_t samples) {
    return (float)(sum / samples) / 131.0f;
}

inline int16_t accelOffsetXFromSum(int32_t sum, int32_t samples) {
    return (int16_t)(-(sum / samples) / 8);
}

inline int16_t accelOffsetYFromSum(int32_t sum, int32_t samples) {
    return (int16_t)(-(sum / samples) / 8);
}

inline int16_t accelOffsetZFromSum(int32_t sum, int32_t samples) {
    return (int16_t)((16384 - (sum / samples)) / 8);
}

}  // namespace calibration
