#pragma once

// Hardware-independent Madgwick IMU filter.
// Uses explicit single-precision math (sqrtf/atan2f/...) so host tests and the
// AVR build operate on the same 32-bit float path as the Rust port.

#include <math.h>
#include <stdint.h>

namespace madgwick {
constexpr float kBeta = 1.0f;       // Higher beta = faster convergence, more noise
constexpr float kDegToRad = 0.0174533f;
constexpr float kRadToDeg = 57.29578f;
}  // namespace madgwick

class MadgwickFilter {
public:
    float q0 = 1.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;
    float invSampleFreq = 0.01f;  // 1/sampleFreq for integration
    float beta = madgwick::kBeta;  // 1.0 main filter; much lower for velocity estimate

    void begin(float freq) { invSampleFreq = 1.0f / freq; }
    void setDeltaTime(float dt) { invSampleFreq = dt; }  // Use actual dt

    void reset() {
        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;
    }

    void updateIMU(float gx, float gy, float gz, float ax, float ay, float az) {
        float recipNorm;
        float s0, s1, s2, s3;
        float qDot1, qDot2, qDot3, qDot4;
        float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

        // Convert gyro from degrees/s to radians/s
        gx *= madgwick::kDegToRad;
        gy *= madgwick::kDegToRad;
        gz *= madgwick::kDegToRad;

        // Rate of change of quaternion from gyroscope
        qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

        // Compute feedback only if accelerometer measurement valid
        if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
            // Normalize accelerometer
            recipNorm = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
            ax *= recipNorm;
            ay *= recipNorm;
            az *= recipNorm;

            // Auxiliary variables
            _2q0 = 2.0f * q0; _2q1 = 2.0f * q1; _2q2 = 2.0f * q2; _2q3 = 2.0f * q3;
            _4q0 = 4.0f * q0; _4q1 = 4.0f * q1; _4q2 = 4.0f * q2;
            _8q1 = 8.0f * q1; _8q2 = 8.0f * q2;
            q0q0 = q0 * q0; q1q1 = q1 * q1; q2q2 = q2 * q2; q3q3 = q3 * q3;

            // Gradient descent corrective step
            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
            s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
            s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

            // Skip the feedback step when the gradient is exactly zero
            // (perfectly level noiseless measurement at identity orientation):
            // normalizing a zero vector would produce 0 * inf = NaN.
            const float sNormSq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
            if (sNormSq > 0.0f) {
                recipNorm = 1.0f / sqrtf(sNormSq);
                s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

                // Apply feedback step
                qDot1 -= beta * s0;
                qDot2 -= beta * s1;
                qDot3 -= beta * s2;
                qDot4 -= beta * s3;
            }
        }

        // Integrate rate of change using actual delta time
        q0 += qDot1 * invSampleFreq;
        q1 += qDot2 * invSampleFreq;
        q2 += qDot3 * invSampleFreq;
        q3 += qDot4 * invSampleFreq;

        // Normalize quaternion
        recipNorm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
    }

    float getRoll() const {
        return atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * madgwick::kRadToDeg;
    }

    float getPitch() const {
        float sinp = 2.0f * (q0 * q2 - q3 * q1);
        if (fabsf(sinp) >= 1.0f) return copysignf(90.0f, sinp);
        return asinf(sinp) * madgwick::kRadToDeg;
    }

    float getYaw() const {
        return atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * madgwick::kRadToDeg;
    }

    // Get gravity vector directly from quaternion (faster than via angles)
    void getGravity(float* gx, float* gy, float* gz) const {
        *gx = 2.0f * (q1 * q3 - q0 * q2);
        *gy = 2.0f * (q0 * q1 + q2 * q3);
        *gz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    }
};
