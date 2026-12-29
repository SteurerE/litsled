/**
 * litsled - Lit Sled Brake Light System
 * Arduino Nano + MPU6050 IMU + WS2812 LED Strip
 *
 * A sled brake light with pitch-reactive rainbow side lights.
 *
 * Features:
 *   - IMU-based brake detection (foot braking)
 *   - Pitch-controlled rainbow animation on side LEDs
 *   - Automatic brake light on rear section
 *
 * Wiring:
 *   MPU6050:
 *     VCC -> 5V
 *     GND -> GND
 *     SCL -> A5
 *     SDA -> A4
 *     INT -> D2 (optional, for interrupt-driven reads)
 *
 *   LED Strip (WS2812/NeoPixel):
 *     VCC -> 5V (external power for many LEDs!)
 *     GND -> GND (shared with Arduino)
 *     DIN -> D6
 *
 * Hardware-independent logic lives in src/logic/ and is covered by host tests
 * in tests/host/.
 */

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include "I2Cdev.h"
#include <FastLED.h>
#include <math.h>

#include "MPU6050.h"

#include "logic/brake_detector.h"
#include "logic/calibration.h"
#include "logic/led_patterns.h"
#include "logic/madgwick.h"
#include "logic/state_estimator.h"

// ============== EEPROM Calibration Storage ==============
#define EEPROM_CAL_ADDR 0

// ============== LED Configuration ==============
#define LED_PIN       6
#define LED_TYPE      WS2812B
#define COLOR_ORDER   GRB
#define BRIGHTNESS    255  // Full brightness (brake light needs max)

// ============== MPU6050 Configuration ==============
const float SAMPLE_RATE_HZ = 500.0f;  // Target sample rate

// ============== Globals ==============
CRGB leds[led_patterns::NUM_LEDS];
MPU6050 mpu;
bool imuAvailable = false;  // Track if IMU is connected and working

state_estimator::StateEstimator estimator;
BrakeDetector brakeDetector;

// Gyro bias (software correction)
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

// Global accel offsets (saved/loaded for calibration storage compatibility)
int16_t accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;

// Sensor ready flag
bool sensorReady = false;

// Timing for sensor fusion
uint32_t lastUpdate = 0;  // micros()
uint32_t updateCount = 0;
uint32_t lastRateCheck = 0;
float actualUpdateRate = 0;

// Persistent state for rainbow animation
static uint16_t rainbowHueOffset = 0;

// ============== Sensor Data (use these in your application) ==============
struct IMUData {
    // Angles in degrees (from Madgwick sensor fusion)
    float roll;
    float pitch;
    float yaw;

    // Debug: raw acceleration (includes gravity)
    float rawAccelX;

    // Debug: estimated gravity X component
    float gravityX;

    // Body-frame linear acceleration in m/s^2 (gravity removed)
    float accelX;  // Forward (along sled direction) - LINEAR (gravity removed)
    float accelY;  // Lateral (left/right)
    float accelZ;  // Vertical (up/down relative to sled)

    // Filtered forward acceleration (use this for brake detection)
    float accelForwardFiltered;

    // Brake detection state
    bool isBraking;           // True when confirmed braking
    bool brakePending;        // True when threshold crossed but not yet confirmed
} imuData;

// ============== Function Declarations ==============
bool initMPU6050();
void updateIMU();
void updateBrakeDetection(float rawAccelX, float forwardSpeed);
void updateLEDs();
void printIMUData();
bool loadCalibration();
void saveCalibration();
void performCalibration();
void checkSerialCommands();

// ============== Setup ==============
void setup() {
    // Initialize serial for debugging (non-blocking - works with or without serial monitor)
    Serial.begin(115200);
    // Note: No blocking wait - firmware runs immediately, serial available when connected
    delay(100);  // Brief delay for serial to initialize
    Serial.println(F("Project Rodel Racelight - IMU Data Logger"));
    Serial.println(F("=========================================="));

    // Initialize I2C
    Wire.begin();
    Wire.setClock(400000);  // 400kHz I2C clock

    // Initialize MPU6050 - continues without IMU if not connected
    imuAvailable = initMPU6050();
    if (!imuAvailable) {
        Serial.println(F("WARNING: MPU6050 not detected! Running in LED-only mode."));
        Serial.println(F("Connect IMU and reset, or continue without brake detection."));
        // Don't hang - continue running for LED testing without IMU
    }

    // Initialize FastLED (no color correction for maximum brightness)
    FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, led_patterns::NUM_LEDS);
    FastLED.setBrightness(BRIGHTNESS);
    FastLED.clear();
    FastLED.show();

    Serial.println(F("\nSystem ready. Send 'c' to recalibrate.\n"));
    Serial.println(F("Pitch\tRoll\tLinX\tRate\tBrake"));
}

// ============== Main Loop ==============
void loop() {
    // Check for serial commands (e.g., 'c' to recalibrate)
    checkSerialCommands();

    // Update IMU (Madgwick sensor fusion)
    updateIMU();

    // Print data at reduced rate
    printIMUData();

    // Update LED display based on brake state
    updateLEDs();
}

// ============== MPU6050 Initialization ==============
bool initMPU6050() {
    Serial.println(F("Initializing MPU6050..."));
    mpu.initialize();

    // Verify connection
    Serial.print(F("Testing MPU6050 connection... "));
    if (!mpu.testConnection()) {
        Serial.println(F("FAILED"));
        return false;
    }
    Serial.println(F("OK"));

    // Configure sensor ranges
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);   // +-250 deg/s
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);   // +-2g

    // Set sample rate divider (1kHz / (1 + 1) = 500Hz)
    // Higher rate = less stale data when we read frequently
    mpu.setRate(1);

    // Configure low-pass filter (reduces noise)
    mpu.setDLPFMode(MPU6050_DLPF_BW_98);

    // Initialize Madgwick filter
    estimator.begin(SAMPLE_RATE_HZ);

    // Try to load calibration from EEPROM
    if (!loadCalibration()) {
        // No valid calibration found - perform new calibration
        Serial.println(F("No stored calibration found."));
        performCalibration();
        saveCalibration();
    }

    Serial.print(F("Using gyro bias (deg/s): "));
    Serial.print(gyroBiasX, 2);
    Serial.print(F(", "));
    Serial.print(gyroBiasY, 2);
    Serial.print(F(", "));
    Serial.println(gyroBiasZ, 2);

    // Extended warmup - run until filter converges
    Serial.print(F("Warming up Madgwick filter"));
    float lastPitch = 0, lastRoll = 0;
    int stableCount = 0;

    for (int i = 0; i < 1000; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

        const state_estimator::ImuSample sample = {ax, ay, az, gx, gy, gz};
        const state_estimator::ScaledMotion s =
            state_estimator::scaleRawMotion(sample, gyroBiasX, gyroBiasY, gyroBiasZ);
        estimator.filter.updateIMU(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);

        if (i % 50 == 49) {
            Serial.print(F("."));
            float pitch = estimator.filter.getPitch();
            float roll = estimator.filter.getRoll();

            if (fabsf(pitch - lastPitch) < 0.5f && fabsf(roll - lastRoll) < 0.5f) {
                stableCount++;
                if (stableCount >= 3) {
                    Serial.println(F(" OK!"));
                    break;
                }
            } else {
                stableCount = 0;
            }
            lastPitch = pitch;
            lastRoll = roll;
        }
        delay(2);
    }
    sensorReady = true;
    Serial.println(F("Madgwick filter ready!"));

    return true;
}

// ============== IMU Update ==============
void updateIMU() {
    if (!imuAvailable || !sensorReady) return;

    uint32_t now = (uint32_t)micros();
    uint32_t elapsed = now - lastUpdate;

    // Rate limiting to match sensor's internal rate (500Hz)
    if (elapsed < 2000UL) return;
    lastUpdate = now;

    // Count successful updates
    updateCount++;
    if (now - lastRateCheck >= 1000000UL) {
        actualUpdateRate = updateCount * 1000000.0f / (now - lastRateCheck);
        updateCount = 0;
        lastRateCheck = now;
    }

    // Pass actual dt to filter
    float dt = elapsed / 1000000.0f;
    if (dt > 0.1f) dt = 0.002f;
    estimator.setDeltaTime(dt);

    // Read raw sensor data
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    const state_estimator::ImuSample sample = {ax, ay, az, gx, gy, gz};
    const state_estimator::AttitudeSample out = estimator.update(sample);

    imuData.roll = out.roll;
    imuData.pitch = out.pitch;
    imuData.yaw = out.yaw;
    imuData.accelX = out.accelX;
    imuData.accelY = out.accelY;
    imuData.accelZ = out.accelZ;
    imuData.rawAccelX = out.rawAccelX;
    imuData.gravityX = out.gravityX;

    // Apply filtering and brake detection
    updateBrakeDetection(out.brakeAccelX, out.forwardSpeed);
}

// ============== Brake Detection ==============
void updateBrakeDetection(float rawAccelX, float forwardSpeed) {
    brakeDetector.update(rawAccelX, forwardSpeed, (uint32_t)millis());

    imuData.accelForwardFiltered = brakeDetector.accelForwardFiltered;
    imuData.isBraking = brakeDetector.isBraking;
    imuData.brakePending = brakeDetector.brakePending;
}

// ============== LED Control ==============
// Main LED update function - called every loop iteration
void updateLEDs() {
    static uint32_t lastLEDUpdate = 0;
    const uint32_t LED_UPDATE_INTERVAL_MS = 20;  // 50 Hz LED refresh

    const uint32_t now = (uint32_t)millis();
    if (now - lastLEDUpdate < LED_UPDATE_INTERVAL_MS) return;
    lastLEDUpdate = now;

    // Update rainbow animation (pitch controls speed)
    led_patterns::updateRainbowHue(rainbowHueOffset, imuData.pitch);

    // Compute full frame: brake section based on state, rainbow section
    led_patterns::LedFrame frame;
    led_patterns::computeLedFrame(frame, brakeDetector.state, now, rainbowHueOffset);

    for (uint8_t i = 0; i < led_patterns::NUM_LEDS; i++) {
        leds[i] = CRGB(frame.leds[i].r, frame.leds[i].g, frame.leds[i].b);
    }

    FastLED.show();
}

// ============== Debug Output ==============
void printIMUData() {
    if (!imuAvailable) return;  // Skip if IMU not connected

    static unsigned long lastPrint = 0;
    static BrakeState lastState = BrakeState::IDLE;

    // Print immediately on brake state change
    bool stateChanged = (brakeDetector.state != lastState);

    // Otherwise print every 500ms (2Hz) to minimize serial overhead
    if (!stateChanged && (millis() - lastPrint < 500)) return;

    lastPrint = millis();
    lastState = brakeDetector.state;

    // Output with actual update rate
    Serial.print(imuData.pitch, 1);
    Serial.print(F("\t"));
    Serial.print(imuData.roll, 1);
    Serial.print(F("\t"));
    Serial.print(imuData.accelX, 2);
    Serial.print(F("\t"));
    Serial.print((int)actualUpdateRate);
    Serial.print(F("Hz\t"));

    // Brake state indicator
    switch (brakeDetector.state) {
        case BrakeState::IDLE:      Serial.println(F("IDLE"));      break;
        case BrakeState::PENDING:   Serial.println(F("PENDING"));   break;
        case BrakeState::BRAKING:   Serial.println(F("BRAKE!"));    break;
        case BrakeState::RELEASING: Serial.println(F("RELEASING")); break;
    }
}

// ============== EEPROM Calibration Functions ==============

bool loadCalibration() {
    uint8_t bytes[calibration::DATA_SIZE];
    for (size_t i = 0; i < calibration::DATA_SIZE; i++) {
        bytes[i] = EEPROM.read(EEPROM_CAL_ADDR + i);
    }

    calibration::CalibrationData cal;
    const calibration::DecodeStatus status = calibration::deserialize(bytes, cal);
    if (status == calibration::DecodeStatus::BAD_MAGIC) {
        Serial.println(F("EEPROM: No valid magic number"));
        return false;
    }
    if (status == calibration::DecodeStatus::BAD_CHECKSUM) {
        Serial.println(F("EEPROM: Checksum mismatch"));
        return false;
    }

    // Load calibration values
    gyroBiasX = cal.gyroBiasX;
    gyroBiasY = cal.gyroBiasY;
    gyroBiasZ = cal.gyroBiasZ;
    accelOffsetX = cal.accelOffsetX;
    accelOffsetY = cal.accelOffsetY;
    accelOffsetZ = cal.accelOffsetZ;

    estimator.gyroBiasX = gyroBiasX;
    estimator.gyroBiasY = gyroBiasY;
    estimator.gyroBiasZ = gyroBiasZ;

    Serial.println(F("Loaded calibration from EEPROM"));
    return true;
}

void saveCalibration() {
    calibration::CalibrationData cal;
    cal.magic = calibration::EEPROM_MAGIC;
    cal.gyroBiasX = gyroBiasX;
    cal.gyroBiasY = gyroBiasY;
    cal.gyroBiasZ = gyroBiasZ;
    cal.accelOffsetX = accelOffsetX;
    cal.accelOffsetY = accelOffsetY;
    cal.accelOffsetZ = accelOffsetZ;
    cal.checksum = 0;

    uint8_t bytes[calibration::DATA_SIZE];
    calibration::serialize(cal, bytes);

    for (size_t i = 0; i < calibration::DATA_SIZE; i++) {
        EEPROM.update(EEPROM_CAL_ADDR + i, bytes[i]);
    }
    Serial.println(F("Calibration saved to EEPROM"));
}

void performCalibration() {
    Serial.println(F("Calibrating (keep FLAT & STILL 2 sec)..."));
    int32_t gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int32_t ax_sum = 0, ay_sum = 0, az_sum = 0;
    const int samples = 200;  // 2 seconds

    for (int i = 0; i < samples; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        gx_sum += gx;
        gy_sum += gy;
        gz_sum += gz;
        ax_sum += ax;
        ay_sum += ay;
        az_sum += az;
        delay(10);
    }

    // Store gyro bias in deg/s (131 LSB/(deg/s) at +-250 deg/s range)
    gyroBiasX = calibration::gyroBiasFromSum(gx_sum, samples);
    gyroBiasY = calibration::gyroBiasFromSum(gy_sum, samples);
    gyroBiasZ = calibration::gyroBiasFromSum(gz_sum, samples);

    // Calculate accel offsets (device must be flat, Z = +1g = 16384 at +-2g range)
    // Offset register scaling is /8
    accelOffsetX = calibration::accelOffsetXFromSum(ax_sum, samples);
    accelOffsetY = calibration::accelOffsetYFromSum(ay_sum, samples);
    accelOffsetZ = calibration::accelOffsetZFromSum(az_sum, samples);

    estimator.gyroBiasX = gyroBiasX;
    estimator.gyroBiasY = gyroBiasY;
    estimator.gyroBiasZ = gyroBiasZ;

    Serial.print(F("Accel offsets: "));
    Serial.print(accelOffsetX);
    Serial.print(F(", "));
    Serial.print(accelOffsetY);
    Serial.print(F(", "));
    Serial.println(accelOffsetZ);

    Serial.println(F("Calibration complete!"));
}

void checkSerialCommands() {
    if (Serial.available() > 0) {
        char cmd = Serial.read();
        if (cmd == 'c' || cmd == 'C') {
            Serial.println(F("\n=== Recalibration requested ==="));
            performCalibration();
            saveCalibration();

            // Re-warm the Madgwick filter
            Serial.println(F("Warming up filter..."));
            for (int i = 0; i < 50; i++) {
                int16_t ax, ay, az, gx, gy, gz;
                mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

                const state_estimator::ImuSample sample = {ax, ay, az, gx, gy, gz};
                const state_estimator::ScaledMotion s =
                    state_estimator::scaleRawMotion(sample, gyroBiasX, gyroBiasY, gyroBiasZ);
                estimator.filter.updateIMU(s.gx_dps, s.gy_dps, s.gz_dps, s.ax_g, s.ay_g, s.az_g);
                delay(10);
            }
            Serial.println(F("Ready!\n"));
        }
    }
}
