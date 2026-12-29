#pragma once

// Hardware-independent IMU state estimation: raw MPU6050 counts -> scaled
// motion -> Madgwick orientation -> gravity compensation -> linear acceleration.

#include <math.h>
#include <stdint.h>

#include "madgwick.h"

namespace state_estimator {

constexpr float G = 9.81f;  // m/s^2
constexpr float kPi = 3.14159265358979323846f;
constexpr float ACCEL_LSB_PER_G = 16384.0f;    // +-2g range
constexpr float GYRO_LSB_PER_DPS = 131.0f;     // +-250 deg/s range

// Low-beta orientation filter used only for velocity estimation. The main
// filter (beta 1.0) absorbs sustained acceleration into pitch, so it cannot
// estimate speed. This filter trusts the gyro and slowly corrects drift.
constexpr float VELOCITY_FILTER_BETA = 0.01f;
constexpr float VELOCITY_DEADBAND_MPS2 = 0.15f;
constexpr float VELOCITY_LEAK_MPS2 = 0.2f;
constexpr float VELOCITY_MAX_MPS = 40.0f;

struct ImuSample {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
};

struct ScaledMotion {
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
};

struct AttitudeSample {
    float roll;   // deg
    float pitch;  // deg
    float yaw;    // deg

    float rawAccelX;  // m/s^2 (includes gravity)

    float gravityX;  // m/s^2
    float gravityY;
    float gravityZ;

    float accelX;  // m/s^2, gravity removed (forward)
    float accelY;  // m/s^2, gravity removed (lateral)
    float accelZ;  // m/s^2, gravity removed (vertical)

    // Low-beta velocity-filter estimates (used for the forward-only brake gate).
    float forwardSpeed;   // m/s, signed
    float brakeAccelX;    // m/s^2 from the low-beta filter (no push rebound)
};

inline ScaledMotion scaleRawMotion(const ImuSample& raw, float gyroBiasX, float gyroBiasY, float gyroBiasZ) {
    ScaledMotion s;
    s.ax_g = raw.ax / ACCEL_LSB_PER_G;
    s.ay_g = raw.ay / ACCEL_LSB_PER_G;
    s.az_g = raw.az / ACCEL_LSB_PER_G;
    s.gx_dps = (raw.gx / GYRO_LSB_PER_DPS) - gyroBiasX;
    s.gy_dps = (raw.gy / GYRO_LSB_PER_DPS) - gyroBiasY;
    s.gz_dps = (raw.gz / GYRO_LSB_PER_DPS) - gyroBiasZ;
    return s;
}

inline void gravityFromAngles(float pitchDeg, float rollDeg, float& gravX, float& gravY, float& gravZ) {
    const float pitchRad = pitchDeg * kPi / 180.0f;
    const float rollRad = rollDeg * kPi / 180.0f;
    gravX = -sinf(pitchRad) * G;
    gravY = sinf(rollRad) * cosf(pitchRad) * G;
    gravZ = cosf(rollRad) * cosf(pitchRad) * G;
}

class StateEstimator {
public:
    MadgwickFilter filter;
    MadgwickFilter velocityFilter;
    float gyroBiasX = 0.0f;
    float gyroBiasY = 0.0f;
    float gyroBiasZ = 0.0f;
    float forwardSpeed = 0.0f;

    void begin(float sampleRateHz) {
        filter.begin(sampleRateHz);
        velocityFilter.beta = VELOCITY_FILTER_BETA;
        velocityFilter.begin(sampleRateHz);
    }
    void setDeltaTime(float dt) {
        filter.setDeltaTime(dt);
        velocityFilter.setDeltaTime(dt);
    }

    AttitudeSample update(const ImuSample& raw) {
        const ScaledMotion s = scaleRawMotion(raw, gyroBiasX, gyroBiasY, gyroBiasZ);
        filter.updateIMU(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);

        AttitudeSample out;
        out.roll = filter.getRoll();
        out.pitch = filter.getPitch();
        out.yaw = filter.getYaw();

        float gravX, gravY, gravZ;
        gravityFromAngles(out.pitch, out.roll, gravX, gravY, gravZ);

        const float rawX = s.ax_g * G;
        const float rawY = s.ay_g * G;
        const float rawZ = s.az_g * G;

        out.rawAccelX = rawX;
        out.gravityX = gravX;
        out.gravityY = gravY;
        out.gravityZ = gravZ;
        out.accelX = rawX - gravX;
        out.accelY = rawY - gravY;
        out.accelZ = rawZ - gravZ;

        // Velocity estimate from the low-beta filter (gyro-driven orientation).
        velocityFilter.updateIMU(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);
        float vgx, vgy, vgz;
        velocityFilter.getGravity(&vgx, &vgy, &vgz);
        const float linearX = s.ax_g * G - vgx * G;
        const float dt = velocityFilter.invSampleFreq;
        float speed = forwardSpeed + linearX * dt;
        if (fabsf(linearX) < VELOCITY_DEADBAND_MPS2) {
            const float leak = VELOCITY_LEAK_MPS2 * dt;
            if (speed > 0.0f) {
                speed = (speed > leak) ? (speed - leak) : 0.0f;
            } else if (speed < 0.0f) {
                speed = (-speed > leak) ? (speed + leak) : 0.0f;
            }
        }
        if (speed < 0.0f) {
            speed = 0.0f;  // forward speed cannot go below zero (stopped/rolling back)
        } else if (speed > VELOCITY_MAX_MPS) {
            speed = VELOCITY_MAX_MPS;
        }
        forwardSpeed = speed;
        out.forwardSpeed = speed;
        out.brakeAccelX = linearX;
        return out;
    }
};

}  // namespace state_estimator
