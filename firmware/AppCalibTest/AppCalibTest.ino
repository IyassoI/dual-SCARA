/**
 * ============================================================================
 * ESP32 4-Axis Hybrid SCARA Calibration, ESP-NOW Sync & Sequencer Controller
 * ============================================================================
 *
 * Hybrid Hardware Architecture (01_SCARA_Arm_PCB v2.0 + DRV8825 + SG90 + Limit Switches):
 *  - Base Rotation (NEMA 17 + DRV8825, 120:21 CAD gear = 5.7143:1, 1/16 ustep = 50.7937 stp/deg)
 *      STEP: GPIO 26 | DIR: GPIO 25 | EN: GPIO 27 | LIMIT: GPIO 16
 *  - Z-Axis Lead Screw (NEMA 17 + DRV8825, top-mounted limit switch at 240.0 mm)
 *      STEP: GPIO 33 | DIR: GPIO 32 | EN: GPIO 14 | LIMIT: GPIO 17
 *  - Elbow Joint (180 deg Positional Servo)   -> GPIO 18 (LEDC Ch 0)
 *  - Gripper Joint (180 deg Positional Servo) -> GPIO 19 (LEDC Ch 1)
 *  - Aux Spot Welder Trigger Output           -> GPIO 23 (NC on Arm PCB; Power/EStop PCB uses J_PROBE)
 *  - Physical E-STOP Pushbutton (Active-LOW)  -> GPIO 34 (NO-to-GND ISR, external 10k PU + RC filter)
 *
 * Features:
 *  - DRV8825-compliant non-blocking trapezoidal-ramped stepper engine
 *  - 2-stage top-homed Z + 0 deg Base homing & 2-stage retracted docking
 *  - ESP-NOW wireless step-completion flags & turn-handoff lockstep sync (no manual MAC config)
 *  - Runtime stepper/servo direction inversion & polarity config saved to ESP32 NVS Flash
 *  - Hardware E-STOP pin + ESP-NOW peer E-STOP broadcast
 *  - Live bring-up DIAG command & JSON telemetry for Web Serial Studio
 *  - Compatible with ESP32 Arduino Core 2.x and Core 3.x
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <Update.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "CalibSequences.h"
#include <esp_idf_version.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// Arm Role, Battery Default & Power-Up Homing
// ============================================================================
#define ARM_ROLE_WELDER         true    // false = Arm 1 (Gripper), true = Arm 2 (Spot Welder)
#define DEFAULT_BATTERY_COUNT   CALIB_DEFAULT_BATTERY_COUNT
#define AUTO_HOME_ON_BOOT       false     // One-time power-up homing (Z UP -> Base 0deg -> Dock)

// ============================================================================
// Wireless Wi-Fi, OTA & Cloud MQTT Bridge Defaults (Overridable via NVS / Serial)
// ============================================================================
#define WIFI_DEFAULT_SSID       ""                  // Set your 2.4 GHz Wi-Fi name (or run: WIFI <ssid>|<pass>)
#define WIFI_DEFAULT_PASS       ""                  // Set your Wi-Fi password
#define MQTT_DEFAULT_HOST       "broker.emqx.io"    // Public MQTT broker (matches Web Studio WSS)
#define MQTT_DEFAULT_PORT       1883                // Plain TCP MQTT port (browser uses WSS 8084)
#define MQTT_DEFAULT_CHANNEL    "scara-iyassoi-v1"  // Unique workcell ID (must match Web Studio!)
#define OTA_PASSWORD            ""                  // Optional ArduinoOTA password

// ============================================================================
// Hardware Pin Allocation (Safe Non-Strapping ESP32 GPIOs)
// ============================================================================
#define ELBOW_PIN                18      // GPIO for Elbow 180 deg Servo
#define GRIPPER_PIN              19      // GPIO for Gripper / Welder Compliance 180 deg Servo
#define ELBOW_PWM_CHANNEL         0      // LEDC channel for ESP32 Core 2.x
#define GRIPPER_PWM_CHANNEL       1
#define WELD_TRIGGER_PIN         23      // Aux Spot Welder Trigger (NC on Arm PCB; Power/EStop PCB uses J_PROBE)
#define MAX_WELD_PULSE_MS       120      // Safety watchdog max weld pulse duration (ms)
#define ESTOP_PIN                34      // Physical NO E-STOP button (PCB Pin 5, RC filter + external 10k PU, FALLING ISR)
#define ENABLE_HARDWARE_ESTOP   false    // false = ignore physical GPIO 34 E-STOP pin/ISR (software E-STOP still active)

// Base Rotation NEMA 17 + DRV8825 (STEP/DIR/EN) + Limit Switch (01_SCARA_Arm_PCB U_DRV1)
#define BASE_STEP_PIN            26      // PCB Pin 10 -> STP1
#define BASE_DIR_PIN             25      // PCB Pin 9  -> DIR1
#define BASE_EN_PIN              27      // PCB Pin 11 -> EN1
#define BASE_LIMIT_PIN           16      // PCB Pin 27 -> J_LIM_BASE (LIM_B_F)

// Z-Axis Lead Screw NEMA 17 + DRV8825 (STEP/DIR/EN) + Top Limit Switch (01_SCARA_Arm_PCB U_DRV2)
#define Z_STEP_PIN               32      // PCB Pin 8  -> STP2
#define Z_DIR_PIN                33      // PCB Pin 7  -> DIR2
#define Z_EN_PIN                 14      // PCB Pin 12 -> EN2 (via JMP1)
#define Z_LIMIT_PIN              17      // PCB Pin 28 -> J_LIM_Z (LIM_Z_F)

// Polarity & DRV8825 Driver Settings
#define STEPPER_EN_ACTIVE_LOW      true   // DRV8825 nENABLE is active-LOW
#define STEPPER_AUTO_DISABLE_IDLE  true   // Enable stepper only while moving, disable after settle
#define STEPPER_IDLE_SETTLE_MS     100UL  // Hold briefly (ms) at end of move before disabling coils
#define BASE_LIMIT_ACTIVE_LOW      true   // false = NC switch (HIGH when hit), true = NO switch / unwired
#define Z_LIMIT_ACTIVE_LOW         false  // false = NC switch (HIGH when hit), true = NO switch / unwired
#define BASE_INVERT_DIR          CALIB_BASE_INVERT_DIR
#define Z_INVERT_DIR             CALIB_Z_INVERT_DIR

// ============================================================================
// Mechanical & Motion Defaults (DRV8825 @ 1/16 Microstepping)
// ============================================================================
// Base Rotation Stepper (CAD Gear Ratio 120:21 = 5.7143:1)
#define BASE_MOTOR_STEPS_PER_REV 200
#define BASE_MICROSTEPS          16
#define BASE_GEAR_RATIO          (CALIB_BASE_GEAR_TEETH / CALIB_BASE_PINION_TEETH)
#define BASE_STEPS_PER_DEG       CALIB_BASE_STEPS_PER_DEG
#define BASE_MIN_DEG             0.0f
#define BASE_MAX_DEG             CALIB_BASE_MAX_DEG
#define BASE_DEFAULT_SPEED_DEG_S 45.0f
#define BASE_ACCEL_DEG_S2        125.0f
#define BASE_HOME_DIR            -1
#define BASE_HOME_POS_DEG        0.0f
#define BASE_HOME_FAST_SPD       25.0f
#define BASE_HOME_SLOW_SPD       6.0f
#define BASE_HOME_BACKOFF_DEG    6.0f

// Z-Axis Lead Screw Stepper (Millimeters above ground: 9.2cm - 24.0cm, Top-Homed)
#define Z_MOTOR_STEPS_PER_REV    200
#define Z_MICROSTEPS             16
#define Z_LEAD_MM_PER_REV        8.0f    // T8 lead screw pitch (overridable via CFG Z / web calibrator)
#define Z_STEPS_PER_MM           CALIB_Z_STEPS_PER_MM
#define Z_MIN_MM                 CALIB_Z_MIN_MM   // 9.2 cm above ground (lowest allowable height)
#define Z_MAX_MM                 CALIB_Z_MAX_MM   // 24.0 cm above ground (top limit switch position)
#define Z_DEFAULT_SPEED_MM_S     25.0f
#define Z_ACCEL_MM_S2            16.0f
#define Z_HOME_DIR               1       // Top-mounted limit switch: drive UP (+1) to home
#define Z_HOME_POS_MM            CALIB_Z_MAX_MM
#define Z_HOME_FAST_SPD          15.0f
#define Z_HOME_SLOW_SPD          3.0f
#define Z_HOME_BACKOFF_MM        4.0f

// 180 deg Servo PWM Configuration
#define SERVO_PWM_FREQ           50      // 50 Hz (20ms period)
#define SERVO_PWM_RES            14      // 14-bit resolution (0 - 16383)
#define SERVO_PERIOD_US          20000
#define SERVO_MIN_PULSE_US       500     // 0 degrees
#define SERVO_MAX_PULSE_US       2500    // 180 degrees
#define SERVO_DEFAULT_SPEED_DEG_S 65.0f
#define SERVO_MIN_SPEED_DEG_S    2.0f
#define SERVO_MAX_SPEED_DEG_S    360.0f

// ============================================================================
// Class: SmoothServo180 (Elbow & Gripper with Runtime Invert & Trim)
// ============================================================================
class SmoothServo180 {
private:
    uint8_t       _pin;
    uint8_t       _channel;
    uint16_t      _minPulseUs;
    uint16_t      _maxPulseUs;
    bool          _invert;
    float         _offsetDeg;

    float         _currentAngle;
    float         _targetAngle;
    float         _speedDegPerSec;
    unsigned long _lastUpdateMicros;
    bool          _isMoving;

    uint32_t angleToDuty(float angle) {
        float logical = constrain(angle, 0.0f, 180.0f);
        float mapped  = _invert ? (180.0f - logical) : logical;
        float clamped = constrain(mapped + _offsetDeg, 0.0f, 180.0f);
        float pulseUs = _minPulseUs + (clamped / 180.0f) * (_maxPulseUs - _minPulseUs);
        uint32_t maxDuty = (1UL << SERVO_PWM_RES) - 1;
        return (uint32_t)(((uint64_t)pulseUs * maxDuty) / SERVO_PERIOD_US);
    }

    void writeDuty(float angle) {
        uint32_t duty = angleToDuty(angle);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
        ledcWrite(_pin, duty);
#else
        ledcWrite(_channel, duty);
#endif
    }

public:
    SmoothServo180()
        : _pin(18), _channel(0),
          _minPulseUs(SERVO_MIN_PULSE_US), _maxPulseUs(SERVO_MAX_PULSE_US),
          _invert(false), _offsetDeg(0.0f),
          _currentAngle(90.0f), _targetAngle(90.0f),
          _speedDegPerSec(SERVO_DEFAULT_SPEED_DEG_S),
          _lastUpdateMicros(0), _isMoving(false) {}

    void attach(uint8_t pin, uint8_t channel,
                uint16_t minPulseUs = SERVO_MIN_PULSE_US,
                uint16_t maxPulseUs = SERVO_MAX_PULSE_US,
                float initialAngle = 90.0f,
                bool invert = false,
                float offsetDeg = 0.0f) {
        _pin = pin;
        _channel = channel;
        _minPulseUs = minPulseUs;
        _maxPulseUs = maxPulseUs;
        _invert = invert;
        _offsetDeg = constrain(offsetDeg, -45.0f, 45.0f);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
        ledcAttach(_pin, SERVO_PWM_FREQ, SERVO_PWM_RES);
#else
        ledcSetup(_channel, SERVO_PWM_FREQ, SERVO_PWM_RES);
        ledcAttachPin(_pin, _channel);
#endif

        _currentAngle = constrain(initialAngle, 0.0f, 180.0f);
        _targetAngle = _currentAngle;
        _isMoving = false;
        _lastUpdateMicros = micros();
        writeDuty(_currentAngle);
    }

    void configureServo(bool invert, uint16_t minPulseUs, uint16_t maxPulseUs, float offsetDeg = 0.0f) {
        _invert = invert;
        _minPulseUs = constrain(minPulseUs, 350, 1200);
        _maxPulseUs = constrain(maxPulseUs, 1500, 2700);
        if (_maxPulseUs <= _minPulseUs + 200) _maxPulseUs = _minPulseUs + 200;
        _offsetDeg = constrain(offsetDeg, -45.0f, 45.0f);
        if (!_isMoving) {
            writeDuty(_currentAngle);
        }
    }

    void setInvert(bool inv) {
        _invert = inv;
        if (!_isMoving) {
            writeDuty(_currentAngle);
        }
    }

    void setSpeed(float speedDegPerSec) {
        _speedDegPerSec = constrain(speedDegPerSec, SERVO_MIN_SPEED_DEG_S, SERVO_MAX_SPEED_DEG_S);
    }

    void moveTo(float targetAngle, float speedDegPerSec = -1.0f) {
        if (speedDegPerSec > 0.0f) {
            setSpeed(speedDegPerSec);
        }
        _targetAngle = constrain(targetAngle, 0.0f, 180.0f);

        if (fabs(_targetAngle - _currentAngle) < 0.05f) {
            _currentAngle = _targetAngle;
            _isMoving = false;
        } else {
            _isMoving = true;
            _lastUpdateMicros = micros();
        }
    }

    void snapTo(float targetAngle) {
        _targetAngle = constrain(targetAngle, 0.0f, 180.0f);
        _currentAngle = _targetAngle;
        _isMoving = false;
        writeDuty(_currentAngle);
    }

    void stop() {
        _targetAngle = _currentAngle;
        _isMoving = false;
    }

    bool update() {
        if (!_isMoving) return false;

        unsigned long now = micros();
        float dt = (now - _lastUpdateMicros) / 1000000.0f;
        _lastUpdateMicros = now;

        if (dt <= 0.0f) return true;
        if (dt > 0.05f) dt = 0.05f;

        float maxStep = _speedDegPerSec * dt;
        float error = _targetAngle - _currentAngle;

        if (fabs(error) <= maxStep) {
            _currentAngle = _targetAngle;
            _isMoving = false;
            writeDuty(_currentAngle);
            return false;
        } else {
            _currentAngle += (error > 0.0f) ? maxStep : -maxStep;
            writeDuty(_currentAngle);
            return true;
        }
    }

    float    getCurrentAngle() const { return _currentAngle; }
    float    getTargetAngle()  const { return _targetAngle; }
    float    getSpeed()        const { return _speedDegPerSec; }
    bool     isMoving()        const { return _isMoving; }
    bool     isInverted()      const { return _invert; }
    uint16_t getMinPulseUs()   const { return _minPulseUs; }
    uint16_t getMaxPulseUs()   const { return _maxPulseUs; }
    float    getOffsetDeg()    const { return _offsetDeg; }
};

// ============================================================================
// Class: SmoothStepper (NEMA 17 + DRV8825 STEP/DIR/EN + Limit Switch Homing)
// ============================================================================
enum HomeState {
    HOME_IDLE = 0,
    HOME_FAST_SEEK,
    HOME_BACKOFF,
    HOME_SLOW_SEEK
};

class SmoothStepper {
private:
    const char*   _name;
    uint8_t       _stepPin;
    uint8_t       _dirPin;
    uint8_t       _enPin;
    uint8_t       _limitPin;
    bool          _invertDir;

    float         _stepsPerUnit;
    float         _minUnits;
    float         _maxUnits;
    float         _speedUnitsPerSec;
    float         _accelUnitsPerSec2;

    int           _homeDir;
    float         _homePosUnits;
    float         _homeFastSpeed;
    float         _homeSlowSpeed;
    float         _homeBackoffUnits;

    long          _currentSteps;
    long          _targetSteps;
    float         _currentSpeedSteps;
    uint32_t      _nextStepMicros;
    int           _lastDirSign;

    bool          _enabled;
    bool          _autoDisableIdle;
    bool          _pendingAutoDisable;
    unsigned long _idleSinceMs;
    bool          _isMoving;
    bool          _isHomed;
    HomeState     _homeState;
    long          _homingStepBudget;
    long          _backoffMovedSteps;
    long          _backoffRequiredSteps;

    bool          _rawLimitState;
    bool          _debouncedLimitState;
    bool          _limitActiveLow;
    unsigned long _lastLimitChangeMs;
    unsigned long _lastLimitPollMs;

    bool readRawLimit() {
        int val = digitalRead(_limitPin);
        return _limitActiveLow ? (val == LOW) : (val == HIGH);
    }

    void updateLimitDebounce() {
        unsigned long nowMs = millis();
        if ((nowMs - _lastLimitPollMs) < 2UL) return;
        _lastLimitPollMs = nowMs;
        bool raw = readRawLimit();
        if (raw != _rawLimitState) {
            _rawLimitState = raw;
            _lastLimitChangeMs = nowMs;
        }
        if ((nowMs - _lastLimitChangeMs) >= 5UL) {
            _debouncedLimitState = _rawLimitState;
        }
    }

    static uint32_t speedToIntervalUs(float sps) {
        if (sps < 10.0f) sps = 10.0f;
        uint32_t us = (uint32_t)(1000000.0f / sps);
        return (us < 45UL) ? 45UL : us;
    }

    // DRV8825 safe pulse widths: DIR setup >= 5us, STEP HIGH >= 5us
    void emitStepPulse(int dir) {
        if (dir != _lastDirSign) {
            bool pinLevel = (dir > 0);
            if (_invertDir) pinLevel = !pinLevel;
            digitalWrite(_dirPin, pinLevel ? HIGH : LOW);
            delayMicroseconds(5);
            _lastDirSign = dir;
        }
        digitalWrite(_stepPin, HIGH);
        delayMicroseconds(5);
        digitalWrite(_stepPin, LOW);
    }

    // Enable DRV8825 only when moving; brief 2 ms wake margin before first pulse
    void ensureEnabledForMove() {
        _pendingAutoDisable = _autoDisableIdle;
        if (!_enabled) {
            setEnabled(true);
            _nextStepMicros = micros() + 2000UL;
        } else if (!_isMoving) {
            _nextStepMicros = micros();
        }
    }

public:
    SmoothStepper()
        : _name("STEPPER"),
          _stepPin(25), _dirPin(26), _enPin(27), _limitPin(32), _invertDir(false),
          _stepsPerUnit(CALIB_BASE_STEPS_PER_DEG), _minUnits(0.0f), _maxUnits(270.0f),
          _speedUnitsPerSec(45.0f), _accelUnitsPerSec2(125.0f),
          _homeDir(-1), _homePosUnits(0.0f), _homeFastSpeed(25.0f), _homeSlowSpeed(6.0f), _homeBackoffUnits(5.0f),
          _currentSteps(0), _targetSteps(0), _currentSpeedSteps(0.0f),
          _nextStepMicros(0), _lastDirSign(0),
          _enabled(false), _autoDisableIdle(STEPPER_AUTO_DISABLE_IDLE), _pendingAutoDisable(false), _idleSinceMs(0),
          _isMoving(false), _isHomed(false),
          _homeState(HOME_IDLE), _homingStepBudget(0),
          _backoffMovedSteps(0), _backoffRequiredSteps(0),
          _rawLimitState(false), _debouncedLimitState(false), _limitActiveLow(true), _lastLimitChangeMs(0), _lastLimitPollMs(0) {}

    void attach(const char* name,
                uint8_t stepPin, uint8_t dirPin, uint8_t enPin, uint8_t limitPin,
                bool invertDir,
                float stepsPerUnit, float minUnits, float maxUnits,
                float defaultSpeed, float accelUnitsPerSec2,
                int homeDir, float homePosUnits, float homeFastSpd, float homeSlowSpd, float homeBackoffUnits) {
        _name = name;
        _stepPin = stepPin;
        _dirPin = dirPin;
        _enPin = enPin;
        _limitPin = limitPin;
        _invertDir = invertDir;

        _stepsPerUnit = max(1.0f, stepsPerUnit);
        _minUnits = minUnits;
        _maxUnits = max(minUnits + 1.0f, maxUnits);
        _speedUnitsPerSec = max(0.5f, defaultSpeed);
        _accelUnitsPerSec2 = max(1.0f, accelUnitsPerSec2);

        _homeDir = (homeDir >= 0) ? 1 : -1;
        _homePosUnits = constrain(homePosUnits, _minUnits, _maxUnits);
        _homeFastSpeed = max(0.5f, homeFastSpd);
        _homeSlowSpeed = max(0.2f, homeSlowSpd);
        _homeBackoffUnits = max(0.5f, homeBackoffUnits);

        pinMode(_stepPin, OUTPUT);
        pinMode(_dirPin, OUTPUT);
        pinMode(_enPin, OUTPUT);
        pinMode(_limitPin, INPUT_PULLUP);

        digitalWrite(_stepPin, LOW);
        digitalWrite(_dirPin, LOW);

        setEnabled(false);
        _pendingAutoDisable = false;

        _rawLimitState = readRawLimit();
        _debouncedLimitState = _rawLimitState;
        _lastLimitChangeMs = millis();
        _lastLimitPollMs = _lastLimitChangeMs;

        _currentSteps = lroundf(_homePosUnits * _stepsPerUnit);
        _targetSteps = _currentSteps;
        _currentSpeedSteps = 0.0f;
        _isMoving = false;
        _isHomed = false;
        _homeState = HOME_IDLE;
        _nextStepMicros = micros();
    }

    void setInvertDir(bool inv) {
        _invertDir = inv;
        _lastDirSign = 0; // Force DIR pin refresh on next step
    }

    bool isInverted() const { return _invertDir; }

    void setLimitActiveLow(bool activeLow) {
        _limitActiveLow = activeLow;
        _rawLimitState = readRawLimit();
        _debouncedLimitState = _rawLimitState;
        _lastLimitChangeMs = millis();
    }

    bool isLimitActiveLow() const { return _limitActiveLow; }

    void setEnabled(bool en) {
        _enabled = en;
        if (STEPPER_EN_ACTIVE_LOW) {
            digitalWrite(_enPin, en ? LOW : HIGH);
        } else {
            digitalWrite(_enPin, en ? HIGH : LOW);
        }
        if (!en) {
            _pendingAutoDisable = false;
            stop();
        }
    }

    bool isEnabled() const { return _enabled; }

    void setSpeed(float speedUnitsPerSec) {
        _speedUnitsPerSec = constrain(speedUnitsPerSec, 0.5f, 1800.0f);
    }

    void configure(float stepsPerUnit, float maxUnits, float minUnits = -1.0f) {
        float currentUnits = getCurrentUnits();
        _stepsPerUnit = max(1.0f, stepsPerUnit);
        if (minUnits >= 0.0f) {
            _minUnits = minUnits;
        }
        if (maxUnits > _minUnits + 1.0f) {
            _maxUnits = maxUnits;
        }
        _homePosUnits = constrain(_homePosUnits, _minUnits, _maxUnits);
        _currentSteps = lroundf(currentUnits * _stepsPerUnit);
        _targetSteps = _currentSteps;
    }

    void startHoming() {
        _rawLimitState = readRawLimit();
        _debouncedLimitState = _rawLimitState;
        _isHomed = false;
        _currentSpeedSteps = 0.0f;
        _backoffMovedSteps = 0;
        _backoffRequiredSteps = lroundf(_homeBackoffUnits * _stepsPerUnit);

        float travelSpan = (_maxUnits - _minUnits) * 1.35f + 20.0f;
        _homingStepBudget = lroundf(travelSpan * _stepsPerUnit);

        if (_debouncedLimitState) {
            _homeState = HOME_BACKOFF;
            _homingStepBudget = _backoffRequiredSteps * 4L;
            Serial.printf("[HOME] %s switch already active -> backing off...\n", _name);
        } else {
            _homeState = HOME_FAST_SEEK;
            Serial.printf("[HOME] %s seeking %s limit switch...\n", _name, (_homeDir > 0 ? "TOP (+)" : "MIN (-)"));
        }
        ensureEnabledForMove();
        _isMoving = true;
    }

    void markZeroHere() {
        _homeState = HOME_IDLE;
        _isMoving = false;
        _currentSpeedSteps = 0.0f;
        _currentSteps = lroundf(_homePosUnits * _stepsPerUnit);
        _targetSteps = _currentSteps;
        _isHomed = true;
        _idleSinceMs = millis();
        Serial.printf("[HOME] %s current position marked as home reference (%.1f).\n", _name, _homePosUnits);
    }

    bool moveTo(float units, float speedUnitsPerSec = -1.0f) {
        if (speedUnitsPerSec > 0.0f) {
            setSpeed(speedUnitsPerSec);
        }
        if (!_isHomed) {
            Serial.printf("[WARN] %s is UNHOMED. Run HOME or ZERO before absolute move.\n", _name);
            return false;
        }
        _homeState = HOME_IDLE;
        float clamped = constrain(units, _minUnits, _maxUnits);
        long newTarget = lroundf(clamped * _stepsPerUnit);
        if (newTarget == _currentSteps) {
            _targetSteps = _currentSteps;
            _isMoving = false;
            _currentSpeedSteps = 0.0f;
            _idleSinceMs = millis();
            return true;
        }
        _targetSteps = newTarget;
        ensureEnabledForMove();
        _isMoving = true;
        return true;
    }

    bool jogBy(float deltaUnits, float speedUnitsPerSec = -1.0f) {
        if (speedUnitsPerSec > 0.0f) {
            setSpeed(speedUnitsPerSec);
        }
        if (_homeState != HOME_IDLE) {
            _homeState = HOME_IDLE;
        }
        long deltaSteps = lroundf(deltaUnits * _stepsPerUnit);
        long newTarget = _currentSteps + deltaSteps;
        if (_isHomed) {
            long minS = lroundf(_minUnits * _stepsPerUnit);
            long maxS = lroundf(_maxUnits * _stepsPerUnit);
            newTarget = constrain(newTarget, minS, maxS);
        }
        _targetSteps = newTarget;
        if (_targetSteps == _currentSteps) {
            _isMoving = false;
            _currentSpeedSteps = 0.0f;
            _idleSinceMs = millis();
            return true;
        }
        ensureEnabledForMove();
        _isMoving = true;
        return true;
    }

    // Raw jog without homed soft-limit clamping (for manual start-point positioning without limit switches)
    bool jogRawBy(float deltaUnits, float speedUnitsPerSec = -1.0f) {
        if (speedUnitsPerSec > 0.0f) {
            setSpeed(speedUnitsPerSec);
        }
        if (_homeState != HOME_IDLE) {
            _homeState = HOME_IDLE;
        }
        long deltaSteps = lroundf(deltaUnits * _stepsPerUnit);
        long newTarget = _currentSteps + deltaSteps;
        _targetSteps = newTarget;
        if (_targetSteps == _currentSteps) {
            _isMoving = false;
            _currentSpeedSteps = 0.0f;
            _idleSinceMs = millis();
            return true;
        }
        ensureEnabledForMove();
        _isMoving = true;
        return true;
    }

    void stop() {
        _homeState = HOME_IDLE;
        _targetSteps = _currentSteps;
        _isMoving = false;
        _currentSpeedSteps = 0.0f;
        _idleSinceMs = millis();
    }

    bool update() {
        updateLimitDebounce();
        if (!_isMoving) {
            if (_enabled && _autoDisableIdle && _pendingAutoDisable &&
                ((millis() - _idleSinceMs) >= STEPPER_IDLE_SETTLE_MS)) {
                _pendingAutoDisable = false;
                setEnabled(false);
            }
            return false;
        }

        uint32_t now = micros();
        float accelSteps = _accelUnitsPerSec2 * _stepsPerUnit;

        // Homing State Machine (phase-locked timing)
        if (_homeState != HOME_IDLE) {
            if (_homeState == HOME_FAST_SEEK) {
                if (_debouncedLimitState) {
                    _homeState = HOME_BACKOFF;
                    _backoffMovedSteps = 0;
                    _homingStepBudget = _backoffRequiredSteps * 4L;
                    _currentSpeedSteps = 0.0f;
                    _nextStepMicros = now;
                    Serial.printf("[HOME] %s switch triggered -> backing off...\n", _name);
                    return true;
                }
                if (_homingStepBudget <= 0) {
                    stop();
                    Serial.printf("[ERROR] %s homing aborted: limit switch not reached within travel.\n", _name);
                    return false;
                }
                if ((int32_t)(now - _nextStepMicros) < 0) return true;

                emitStepPulse(_homeDir);
                _currentSteps += _homeDir;
                _homingStepBudget--;

                float targetSpd = _homeFastSpeed * _stepsPerUnit;
                float minStart = min(targetSpd, max(100.0f, sqrtf(2.0f * accelSteps)));
                if (_currentSpeedSteps < minStart) _currentSpeedSteps = minStart;
                float dtStep = 1.0f / max(10.0f, _currentSpeedSteps);
                _currentSpeedSteps = min(targetSpd, _currentSpeedSteps + accelSteps * dtStep);

                uint32_t intervalUs = speedToIntervalUs(_currentSpeedSteps);
                _nextStepMicros += intervalUs;
                if ((int32_t)(micros() - _nextStepMicros) >= 0) {
                    _nextStepMicros = micros() + intervalUs;
                }
                return true;
            }

            if (_homeState == HOME_BACKOFF) {
                if (_backoffMovedSteps >= _backoffRequiredSteps && !_debouncedLimitState) {
                    _homeState = HOME_SLOW_SEEK;
                    _homingStepBudget = _backoffRequiredSteps * 4L + 200L;
                    _currentSpeedSteps = 0.0f;
                    _nextStepMicros = now;
                    Serial.printf("[HOME] %s slow seeking precise zero...\n", _name);
                    return true;
                }
                if (_homingStepBudget <= 0) {
                    stop();
                    Serial.printf("[ERROR] %s homing aborted: limit switch stuck active during backoff.\n", _name);
                    return false;
                }
                if ((int32_t)(now - _nextStepMicros) < 0) return true;

                int backoffDir = -_homeDir;
                emitStepPulse(backoffDir);
                _currentSteps += backoffDir;
                _backoffMovedSteps++;
                _homingStepBudget--;

                float targetSpd = _homeFastSpeed * _stepsPerUnit * 0.6f;
                float minStart = min(targetSpd, max(100.0f, sqrtf(2.0f * accelSteps)));
                if (_currentSpeedSteps < minStart) _currentSpeedSteps = minStart;
                float dtStep = 1.0f / max(10.0f, _currentSpeedSteps);
                _currentSpeedSteps = min(targetSpd, _currentSpeedSteps + accelSteps * dtStep);

                uint32_t intervalUs = speedToIntervalUs(_currentSpeedSteps);
                _nextStepMicros += intervalUs;
                if ((int32_t)(micros() - _nextStepMicros) >= 0) {
                    _nextStepMicros = micros() + intervalUs;
                }
                return true;
            }

            if (_homeState == HOME_SLOW_SEEK) {
                if (_debouncedLimitState) {
                    _currentSteps = lroundf(_homePosUnits * _stepsPerUnit);
                    _targetSteps = _currentSteps;
                    _currentSpeedSteps = 0.0f;
                    _isMoving = false;
                    _isHomed = true;
                    _homeState = HOME_IDLE;
                    _idleSinceMs = millis();
                    Serial.printf("[HOME] %s homed at starting position %.1f.\n", _name, _homePosUnits);
                    return false;
                }
                if (_homingStepBudget <= 0) {
                    stop();
                    Serial.printf("[ERROR] %s slow homing aborted: switch failed to re-trigger.\n", _name);
                    return false;
                }
                if ((int32_t)(now - _nextStepMicros) < 0) return true;

                emitStepPulse(_homeDir);
                _currentSteps += _homeDir;
                _homingStepBudget--;

                float slowSpd = max(15.0f, _homeSlowSpeed * _stepsPerUnit);
                _currentSpeedSteps = slowSpd;
                uint32_t intervalUs = speedToIntervalUs(slowSpd);
                _nextStepMicros += intervalUs;
                if ((int32_t)(micros() - _nextStepMicros) >= 0) {
                    _nextStepMicros = micros() + intervalUs;
                }
                return true;
            }
        }

        // Normal Phase-Locked Trapezoidal Positioning / Jogging (matches DRV8825_StepperBench engine)
        long remaining = _targetSteps - _currentSteps;
        if (remaining == 0) {
            _isMoving = false;
            _currentSpeedSteps = 0.0f;
            _idleSinceMs = millis();
            return false;
        }

        int dir = (remaining > 0) ? 1 : -1;

        // Runtime limit-switch protection when traveling toward home switch
        if (dir == _homeDir && _debouncedLimitState) {
            _targetSteps = _currentSteps;
            _isMoving = false;
            _currentSpeedSteps = 0.0f;
            _idleSinceMs = millis();
            Serial.printf("[LIMIT] %s switch hit! Motion halted safely.\n", _name);
            return false;
        }

        if ((int32_t)(now - _nextStepMicros) < 0) {
            return true;
        }

        emitStepPulse(dir);
        _currentSteps += dir;
        remaining = _targetSteps - _currentSteps;

        if (remaining == 0) {
            _isMoving = false;
            _currentSpeedSteps = 0.0f;
            _idleSinceMs = millis();
            return false;
        }

        float maxSpdSteps = max(15.0f, _speedUnitsPerSec * _stepsPerUnit);
        float minStart = min(maxSpdSteps, max(100.0f, sqrtf(2.0f * accelSteps)));

        if (_currentSpeedSteps < minStart) {
            _currentSpeedSteps = minStart;
        }

        float dtStep = 1.0f / max(10.0f, _currentSpeedSteps);
        float dvSq = (_currentSpeedSteps * _currentSpeedSteps) - (minStart * minStart);
        float stopDist = (dvSq > 0.0f && accelSteps > 0.0f) ? (dvSq / (2.0f * accelSteps)) : 0.0f;
        long absRem = labs(remaining);

        if ((float)absRem <= ceilf(stopDist)) {
            _currentSpeedSteps = max(minStart, _currentSpeedSteps - accelSteps * dtStep);
        } else if (_currentSpeedSteps < maxSpdSteps) {
            _currentSpeedSteps = min(maxSpdSteps, _currentSpeedSteps + accelSteps * dtStep);
        } else if (_currentSpeedSteps > maxSpdSteps) {
            _currentSpeedSteps = max(maxSpdSteps, _currentSpeedSteps - accelSteps * dtStep);
        }

        uint32_t intervalUs = speedToIntervalUs(_currentSpeedSteps);
        _nextStepMicros += intervalUs;
        if ((int32_t)(micros() - _nextStepMicros) >= 0) {
            _nextStepMicros = micros() + intervalUs;
        }
        return true;
    }

    float getCurrentUnits() const { return (float)_currentSteps / _stepsPerUnit; }
    float getTargetUnits()  const { return (float)_targetSteps  / _stepsPerUnit; }
    long  getCurrentSteps() const { return _currentSteps; }
    long  getStepsFromHome() const { return _currentSteps - lroundf(_homePosUnits * _stepsPerUnit); }
    float getSpeed()        const { return _speedUnitsPerSec; }
    float getStepsPerUnit() const { return _stepsPerUnit; }
    float getMinUnits()     const { return _minUnits; }
    float getMaxUnits()     const { return _maxUnits; }
    float getHomePosUnits() const { return _homePosUnits; }
    bool  isMoving()        const { return _isMoving; }
    bool  isHomed()         const { return _isHomed; }
    bool  isHoming()        const { return _homeState != HOME_IDLE; }
    bool  getLimitState()   const { return _debouncedLimitState; }
};

// ============================================================================
// Global Motor Instances & Configuration State
// ============================================================================
SmoothStepper  baseStepper;
SmoothStepper  zStepper;
SmoothServo180 elbowServo;
SmoothServo180 gripperServo;

enum HomeAllPhase { HOME_ALL_NONE = 0, HOME_ALL_Z, HOME_ALL_BASE };
HomeAllPhase homeAllPhase = HOME_ALL_NONE;

bool         armRoleWelder   = ARM_ROLE_WELDER;
uint8_t      activeBatteryCount = DEFAULT_BATTERY_COUNT;
volatile bool weldActiveHigh  = CALIB_WELD_ACTIVE_HIGH;
bool         autoHomeOnBoot  = AUTO_HOME_ON_BOOT;
bool         nvsHasSavedData = false;
Preferences  scaraPrefs;
#define NVS_MAGIC_V2 0x53434132UL

// Spot Welder Pulse Controller (Active-HIGH or Active-LOW Opto/Relay)
bool          weldActive = false;
unsigned long weldEndMs  = 0;

void writeWeldPin(bool active) {
    bool level = weldActiveHigh ? active : !active;
    digitalWrite(WELD_TRIGGER_PIN, level ? HIGH : LOW);
}

void triggerWeldPulse(unsigned long ms) {
    unsigned long clampedMs = constrain(ms, 10UL, (unsigned long)MAX_WELD_PULSE_MS);
    writeWeldPin(true);
    weldActive = true;
    weldEndMs = millis() + clampedMs;
    Serial.printf("[WELD] Triggered spot weld pulse for %lu ms (%s).\n",
                  clampedMs, weldActiveHigh ? "ACTIVE-HIGH" : "ACTIVE-LOW");
}

void updateWeldPulse() {
    if (weldActive && (long)(millis() - weldEndMs) >= 0) {
        writeWeldPin(false);
        weldActive = false;
        Serial.println(F("[WELD] Pulse complete."));
    }
}

// ============================================================================
// ESP-NOW Wireless Inter-Arm Step Flag & Handoff Protocol
// ============================================================================
#define SYNC_PKT_MAGIC 0x5343A1B2UL

enum SyncMsgType : uint8_t {
    SYNC_MSG_HEARTBEAT    = 0,
    SYNC_MSG_STEP_REACHED = 1,
    SYNC_MSG_HANDOFF_GO   = 2,
    SYNC_MSG_CYCLE_START  = 3,
    SYNC_MSG_ESTOP        = 4,
    SYNC_MSG_RESUME       = 5
};

struct __attribute__((packed)) ScaraSyncPacket {
    uint32_t magic;
    uint8_t  senderRole;   // 1 = Arm 1, 2 = Arm 2
    uint8_t  msgType;      // SyncMsgType
    uint8_t  stepIndex;    // 1-based step index reached
    uint8_t  totalSteps;
    uint8_t  syncFlag;     // StepSyncFlag
    uint8_t  batteryCount; // 1..3
    uint8_t  armState;     // 0=idle, 1=homing, 2=moving, 3=wait_sync, 4=docking
    uint32_t seqNonce;
};

const uint8_t ESPNOW_BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool          espNowReady       = false;
uint32_t      espNowTxNonce     = 1;
uint32_t      lastPeerNonce     = 0;
unsigned long lastPeerRxMs      = 0;
unsigned long lastHeartbeatTxMs = 0;
uint8_t       peerLastStep      = 0;
uint8_t       peerLastTotal     = 0;
uint8_t       peerLastState     = 0;
bool          peerHandoffReady  = false;
char          espMacStr[18]     = "00:00:00:00:00:00";

#define ESPNOW_RX_QUEUE_CAP 8
static portMUX_TYPE    espNowMux = portMUX_INITIALIZER_UNLOCKED;
static ScaraSyncPacket espNowRxQueue[ESPNOW_RX_QUEUE_CAP];
static volatile uint8_t espNowRxHead = 0;
static volatile uint8_t espNowRxTail = 0;

// Forward declarations
void emergencyStop(bool broadcastToPeer = true);
void resumeFromEstop(bool broadcastToPeer = true);
void loadPresetSequence(uint8_t batteryCount, bool isWelder);
void startSequencePlayback(int loops = 1);
void sendTelemetry(bool force = false);
void handleSerialCommand(const char* rawLine);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onEspNowRecv(const esp_now_recv_info_t* recvInfo, const uint8_t* data, int len) {
    (void)recvInfo;
#else
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    (void)mac;
#endif
    if (len != (int)sizeof(ScaraSyncPacket)) return;
    ScaraSyncPacket pkt;
    memcpy(&pkt, data, sizeof(ScaraSyncPacket));
    if (pkt.magic != SYNC_PKT_MAGIC) return;

    portENTER_CRITICAL(&espNowMux);
    uint8_t nextHead = (uint8_t)((espNowRxHead + 1) % ESPNOW_RX_QUEUE_CAP);
    if (nextHead != espNowRxTail) {
        espNowRxQueue[espNowRxHead] = pkt;
        espNowRxHead = nextHead;
    }
    portEXIT_CRITICAL(&espNowMux);
}

#define MAX_SEQUENCE_STEPS 64
SequenceStep sequenceBuffer[MAX_SEQUENCE_STEPS];
uint8_t      sequenceCount = 0;
int          currentStepIndex = -1;
bool         isSequenceRunning = false;
int          sequenceLoopsRemaining = 0; // -1 for infinite, 1 for once

enum StepPhase { PHASE_IDLE, PHASE_MOVING, PHASE_DWELL, PHASE_WAIT_SYNC };
StepPhase     stepPhase = PHASE_IDLE;
unsigned long stepPhaseStartTime = 0;

bool          rawEstopState          = false;
bool          debouncedEstopState    = false;
unsigned long lastEstopChangeMs      = 0;
unsigned long lastEstopPollMs        = 0;

volatile bool     estopIsrTriggered  = false;
volatile uint32_t lastEstopIsrUs     = 0;

void IRAM_ATTR onHardwareEstopISR() {
    if (digitalRead(ESTOP_PIN) != LOW) return;
    uint32_t nowUs = micros();
    if ((uint32_t)(nowUs - lastEstopIsrUs) < 50000UL) return; // 50 ms contact-bounce filter
    lastEstopIsrUs = nowUs;
    // Immediate hardware cutoff in ISR (zero loop latency)
    digitalWrite(WELD_TRIGGER_PIN, weldActiveHigh ? LOW : HIGH);
    digitalWrite(BASE_EN_PIN, STEPPER_EN_ACTIVE_LOW ? HIGH : LOW);
    digitalWrite(Z_EN_PIN, STEPPER_EN_ACTIVE_LOW ? HIGH : LOW);
    estopIsrTriggered = true;
}

bool          softwareEstopLatched   = false;
bool          canResumeSequence      = false;
int           resumeStepIndex        = -1;
StepPhase     resumeStepPhase        = PHASE_IDLE;
int           resumeLoopsRemaining   = 1;
bool          resumePeerHandoffReady = false;

void clearResumeCheckpoint() {
    canResumeSequence      = false;
    resumeStepIndex        = -1;
    resumeStepPhase        = PHASE_IDLE;
    resumeLoopsRemaining   = 1;
    resumePeerHandoffReady = false;
}

enum DockPhase { DOCK_IDLE = 0, DOCK_LIFT_Z, DOCK_RETRACT_AWAY };
DockPhase dockPhase = DOCK_IDLE;
bool      dockAfterHomeAll = false;
bool      bootHomingDone = false;

uint8_t getCurrentArmStateCode() {
    if (debouncedEstopState || softwareEstopLatched) return 5;
    if (homeAllPhase != HOME_ALL_NONE || baseStepper.isHoming() || zStepper.isHoming()) return 1;
    if (dockPhase != DOCK_IDLE) return 4;
    if (isSequenceRunning) return (stepPhase == PHASE_WAIT_SYNC) ? 3 : 2;
    if (baseStepper.isMoving() || zStepper.isMoving() || elbowServo.isMoving() || gripperServo.isMoving()) return 2;
    return 0;
}

bool espNowSendPacket(SyncMsgType msgType, uint8_t stepIdx, uint8_t totalSt, uint8_t syncFlag, uint8_t repeats = 1) {
    if (!espNowReady) return false;
    ScaraSyncPacket pkt;
    pkt.magic        = SYNC_PKT_MAGIC;
    pkt.senderRole   = armRoleWelder ? 2 : 1;
    pkt.msgType      = (uint8_t)msgType;
    pkt.stepIndex    = stepIdx;
    pkt.totalSteps   = totalSt;
    pkt.syncFlag     = syncFlag;
    pkt.batteryCount = activeBatteryCount;
    pkt.armState     = getCurrentArmStateCode();
    pkt.seqNonce     = espNowTxNonce++;

    bool ok = true;
    for (uint8_t i = 0; i < repeats; i++) {
        if (i > 0) delay(4);
        if (esp_now_send(ESPNOW_BROADCAST_MAC, (const uint8_t*)&pkt, sizeof(pkt)) != ESP_OK) {
            ok = false;
        }
    }
    return ok;
}

void initEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    delay(20);
    String mac = WiFi.macAddress();
    mac.toCharArray(espMacStr, sizeof(espMacStr));

    if (esp_now_init() != ESP_OK) {
        espNowReady = false;
        Serial.println(F("[SYNC] WARN: ESP-NOW init failed (USB standalone still works)."));
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, ESPNOW_BROADCAST_MAC, 6);
    peerInfo.ifidx = WIFI_IF_STA;
    peerInfo.channel = 0; // 0 = follow active Wi-Fi channel (Router channel or fallback Ch1)
    peerInfo.encrypt = false;
    if (!esp_now_is_peer_exist(ESPNOW_BROADCAST_MAC)) {
        if (esp_now_add_peer(&peerInfo) != ESP_OK) {
            espNowReady = false;
            Serial.println(F("[SYNC] WARN: Failed to register ESP-NOW broadcast peer."));
            return;
        }
    }
    lastHeartbeatTxMs = 0;
    espNowReady = true;
    uint8_t ch = 0;
    wifi_second_chan_t ch2 = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&ch, &ch2);
    Serial.printf("[SYNC] ESP-NOW Ready (Ch%u Broadcast Sync) | MAC: %s | Role: Arm %d\n",
                  (unsigned)ch, espMacStr, armRoleWelder ? 2 : 1);
}

bool isPeerOnline() {
    return espNowReady && (lastPeerRxMs > 0) && ((millis() - lastPeerRxMs) < 5000UL);
}

void processEspNowMailbox() {
    uint8_t myRole = armRoleWelder ? 2 : 1;
    static unsigned long lastSameRoleWarnMs = 0;
    while (true) {
        ScaraSyncPacket pkt;
        bool hasPkt = false;
        portENTER_CRITICAL(&espNowMux);
        if (espNowRxTail != espNowRxHead) {
            pkt = espNowRxQueue[espNowRxTail];
            espNowRxTail = (uint8_t)((espNowRxTail + 1) % ESPNOW_RX_QUEUE_CAP);
            hasPkt = true;
        }
        portEXIT_CRITICAL(&espNowMux);
        if (!hasPkt) break;

        if (pkt.senderRole == myRole) {
            if (millis() - lastSameRoleWarnMs >= 5000UL) {
                lastSameRoleWarnMs = millis();
                Serial.printf("[SYNC][WARN] Heard another ESP32 with SAME Role (Arm %u)! Run ROLE 2 + SEQ_SAVE on Welder!\n", myRole);
            }
            continue;
        }
        lastPeerRxMs  = millis();
        peerLastState = pkt.armState;

        if (pkt.seqNonce == lastPeerNonce) continue; // Deduplicate burst repeats
        lastPeerNonce = pkt.seqNonce;

        if (pkt.stepIndex > 0) {
            peerLastStep  = pkt.stepIndex;
            peerLastTotal = pkt.totalSteps;
        }

        if (pkt.msgType == SYNC_MSG_STEP_REACHED) {
            Serial.printf("[SYNC] RX Arm %u STEP_REACHED #%u/%u (flag=%u)\n",
                          pkt.senderRole, pkt.stepIndex, pkt.totalSteps, pkt.syncFlag);
            sendTelemetry();
        } else if (pkt.msgType == SYNC_MSG_HANDOFF_GO) {
            peerHandoffReady = true;
            Serial.printf("[SYNC] RX Arm %u HANDOFF_GO! Peer cleared/done.\n", pkt.senderRole);
            sendTelemetry();
        } else if (pkt.msgType == SYNC_MSG_CYCLE_START) {
            Serial.printf("[SYNC] RX CYCLE_START (batteries=%u) from Arm %u!\n", pkt.batteryCount, pkt.senderRole);
            peerHandoffReady = false;
            uint8_t reqBatt = constrain(pkt.batteryCount, 1, 3);
            if (!nvsHasSavedData && reqBatt != activeBatteryCount) {
                loadPresetSequence(reqBatt, armRoleWelder);
            }
            if (baseStepper.isHomed() && zStepper.isHomed()) {
                startSequencePlayback(1);
            } else {
                Serial.println(F("[SYNC] Cannot auto-start peer cycle: motors not homed yet!"));
            }
        } else if (pkt.msgType == SYNC_MSG_ESTOP) {
            Serial.println(F("[SYNC] RX E-STOP FROM PEER! Halting local hardware!"));
            emergencyStop(false);
        } else if (pkt.msgType == SYNC_MSG_RESUME) {
            Serial.println(F("[SYNC] RX RESUME FROM PEER! Resuming local arm..."));
            resumeFromEstop(false);
        }
    }

    unsigned long now = millis();
    if (espNowReady && !baseStepper.isMoving() && !zStepper.isMoving() && (now - lastHeartbeatTxMs >= 1500UL)) {
        lastHeartbeatTxMs = now;
        espNowSendPacket(SYNC_MSG_HEARTBEAT, (uint8_t)(currentStepIndex + 1), sequenceCount, 0, 1);
    }
}

// Physical Hardware E-STOP Pin Interrupt & Debouncer (GPIO 34, Normally-Open to GND w/ external 10k PU)
void updateHardwareEStop() {
#if !ENABLE_HARDWARE_ESTOP
    estopIsrTriggered = false;
    rawEstopState = false;
    debouncedEstopState = false;
    return;
#else
    if (estopIsrTriggered) {
        estopIsrTriggered = false;
        rawEstopState = (digitalRead(ESTOP_PIN) == LOW);
        debouncedEstopState = rawEstopState;
        lastEstopChangeMs = millis();
        Serial.printf("[ALERT] PHYSICAL E-STOP INTERRUPT TRIGGERED (GPIO %d)!\n", ESTOP_PIN);
        emergencyStop(true);
        return;
    }
    unsigned long nowMs = millis();
    if ((nowMs - lastEstopPollMs) < 2UL) return;
    lastEstopPollMs = nowMs;
    bool raw = (digitalRead(ESTOP_PIN) == LOW);
    if (raw != rawEstopState) {
        rawEstopState = raw;
        lastEstopChangeMs = nowMs;
    }
    if ((nowMs - lastEstopChangeMs) >= 15UL) {
        if (raw != debouncedEstopState) {
            debouncedEstopState = raw;
            if (debouncedEstopState) {
                if (!softwareEstopLatched) {
                    Serial.println(F("[ALERT] PHYSICAL E-STOP BUTTON PRESSED!"));
                    emergencyStop(true);
                } else {
                    sendTelemetry(true);
                }
            } else {
                Serial.println(F("[INFO] Physical E-STOP released (latched). Use RESUME or HOME to continue."));
                sendTelemetry(true);
            }
        }
    }
#endif
}

// ============================================================================
// Wireless Wi-Fi, OTA (ArduinoOTA + Web /update) & Cloud MQTT Bridge
// ============================================================================
String        wifiSsid = WIFI_DEFAULT_SSID;
String        wifiPass = WIFI_DEFAULT_PASS;
String        mqttHost = MQTT_DEFAULT_HOST;
uint16_t      mqttPort = MQTT_DEFAULT_PORT;
String        mqttChannel = MQTT_DEFAULT_CHANNEL;
char          espIpStr[20] = "0.0.0.0";
bool          otaInitialized = false;
unsigned long lastWifiReconnectMs = 0;
unsigned long lastMqttReconnectMs = 0;
unsigned long lastMqttTelMs       = 0;
unsigned long lastIdleMqttBeatMs  = 0;

WebServer otaWebServer(80);

class MiniMqttClient {
private:
    WiFiClient    _sock;
    bool          _connected = false;
    unsigned long _lastPingMs = 0;
    uint16_t      _pktId = 1;
    uint8_t       _rxBuf[640];
    size_t        _rxLen = 0;

    static void putUtf8(uint8_t* dst, size_t& pos, const char* s) {
        size_t n = strlen(s);
        dst[pos++] = (uint8_t)(n >> 8);
        dst[pos++] = (uint8_t)(n & 0xFF);
        memcpy(dst + pos, s, n);
        pos += n;
    }

    static size_t encodeRemLen(uint8_t* out, size_t len) {
        size_t i = 0;
        do {
            uint8_t b = (uint8_t)(len % 128);
            len /= 128;
            if (len > 0) b |= 0x80;
            out[i++] = b;
        } while (len > 0);
        return i;
    }

    bool sendSubscribe(const char* topic) {
        if (!_sock.connected()) return false;
        uint8_t body[160];
        size_t pos = 0;
        uint16_t pid = _pktId++;
        if (_pktId == 0) _pktId = 1;
        body[pos++] = (uint8_t)(pid >> 8);
        body[pos++] = (uint8_t)(pid & 0xFF);
        putUtf8(body, pos, topic);
        body[pos++] = 0; // QoS 0
        uint8_t hdr[5];
        hdr[0] = 0x82;
        size_t hlen = 1 + encodeRemLen(hdr + 1, pos);
        _sock.write(hdr, hlen);
        _sock.write(body, pos);
        return true;
    }

public:
    bool isConnected() {
        if (_connected && !_sock.connected()) {
            _connected = false;
        }
        return _connected;
    }

    void disconnect() {
        if (_sock.connected()) {
            uint8_t disc[2] = {0xE0, 0x00};
            _sock.write(disc, 2);
            _sock.stop();
        }
        _connected = false;
        _rxLen = 0;
    }

    bool connect(const char* host, uint16_t port, const char* clientId, const char* sub1, const char* sub2) {
        disconnect();
        _sock.setTimeout(1500);
        if (!_sock.connect(host, port, 1500)) {
            return false;
        }
        uint8_t body[192];
        size_t pos = 0;
        putUtf8(body, pos, "MQTT");
        body[pos++] = 4;    // Protocol level 3.1.1
        body[pos++] = 0x02; // Clean session
        body[pos++] = 0;    // Keepalive MSB
        body[pos++] = 30;   // Keepalive LSB (30s)
        putUtf8(body, pos, clientId);

        uint8_t hdr[5];
        hdr[0] = 0x10;
        size_t hlen = 1 + encodeRemLen(hdr + 1, pos);
        _sock.write(hdr, hlen);
        _sock.write(body, pos);

        unsigned long waitStart = millis();
        while (_sock.available() < 4 && (millis() - waitStart) < 1200UL) {
            delay(5);
        }
        if (_sock.available() < 4) {
            _sock.stop();
            return false;
        }
        uint8_t ack[4];
        _sock.readBytes(ack, 4);
        if (ack[0] != 0x20 || ack[3] != 0x00) {
            _sock.stop();
            return false;
        }
        _connected = true;
        _lastPingMs = millis();
        if (sub1 && sub1[0]) sendSubscribe(sub1);
        if (sub2 && sub2[0]) sendSubscribe(sub2);
        return true;
    }

    bool publish(const char* topic, const char* payload) {
        if (!isConnected()) return false;
        size_t tLen = strlen(topic);
        size_t pLen = strlen(payload);
        size_t remLen = 2 + tLen + pLen;
        uint8_t hdr[8];
        hdr[0] = 0x30;
        size_t hlen = 1 + encodeRemLen(hdr + 1, remLen);
        hdr[hlen++] = (uint8_t)(tLen >> 8);
        hdr[hlen++] = (uint8_t)(tLen & 0xFF);
        if (_sock.write(hdr, hlen) == 0) { _connected = false; return false; }
        if (tLen > 0) _sock.write((const uint8_t*)topic, tLen);
        if (pLen > 0) _sock.write((const uint8_t*)payload, pLen);
        return true;
    }

    void keepAlive() {
        if (!isConnected()) return;
        unsigned long now = millis();
        if (now - _lastPingMs >= 12000UL) {
            _lastPingMs = now;
            uint8_t ping[2] = {0xC0, 0x00};
            _sock.write(ping, 2);
        }
    }

    void pollRx(void (*onCmd)(const char* cmd)) {
        if (!isConnected()) return;
        while (_sock.available() > 0 && _rxLen < sizeof(_rxBuf)) {
            int r = _sock.read(_rxBuf + _rxLen, sizeof(_rxBuf) - _rxLen);
            if (r <= 0) break;
            _rxLen += (size_t)r;
        }
        size_t offset = 0;
        while (offset + 2 <= _rxLen) {
            uint8_t ptype = _rxBuf[offset];
            uint32_t mult = 1;
            uint32_t remLen = 0;
            size_t lenBytes = 0;
            bool completeLen = false;
            for (size_t i = 1; i <= 4 && (offset + i) < _rxLen; i++) {
                uint8_t b = _rxBuf[offset + i];
                remLen += (uint32_t)(b & 0x7F) * mult;
                mult *= 128;
                lenBytes = i;
                if ((b & 0x80) == 0) { completeLen = true; break; }
            }
            if (!completeLen) break;
            size_t totalPkt = 1 + lenBytes + remLen;
            if (totalPkt > sizeof(_rxBuf)) {
                _rxLen = 0;
                return;
            }
            if (offset + totalPkt > _rxLen) break;

            if ((ptype & 0xF0) == 0x30) {
                size_t p = offset + 1 + lenBytes;
                if (p + 2 <= offset + totalPkt) {
                    uint16_t tLen = ((uint16_t)_rxBuf[p] << 8) | _rxBuf[p + 1];
                    p += 2 + tLen;
                    if ((ptype & 0x06) != 0 && p + 2 <= offset + totalPkt) p += 2;
                    if (p <= offset + totalPkt) {
                        size_t payLen = (offset + totalPkt) - p;
                        char cmdBuf[192];
                        size_t copyLen = min(payLen, sizeof(cmdBuf) - 1);
                        memcpy(cmdBuf, _rxBuf + p, copyLen);
                        cmdBuf[copyLen] = '\0';
                        if (onCmd && copyLen > 0) onCmd(cmdBuf);
                    }
                }
            }
            offset += totalPkt;
        }
        if (offset > 0) {
            if (offset < _rxLen) {
                memmove(_rxBuf, _rxBuf + offset, _rxLen - offset);
                _rxLen -= offset;
            } else {
                _rxLen = 0;
            }
        }
    }
};

MiniMqttClient mqttClient;

void onMqttCommand(const char* cmd) {
    handleSerialCommand(cmd);
}

void saveNetConfigToNvs() {
    if (!scaraPrefs.begin("scara_net", false)) return;
    scaraPrefs.putString("ssid", wifiSsid);
    scaraPrefs.putString("pass", wifiPass);
    scaraPrefs.putString("mhost", mqttHost);
    scaraPrefs.putUShort("mport", mqttPort);
    scaraPrefs.putString("mchan", mqttChannel);
    scaraPrefs.end();
    Serial.println(F("[NET] Saved Wi-Fi & MQTT settings to ESP32 NVS."));
}

void loadNetConfigFromNvs() {
    if (!scaraPrefs.begin("scara_net", true)) return;
    if (scaraPrefs.isKey("ssid"))  wifiSsid    = scaraPrefs.getString("ssid", WIFI_DEFAULT_SSID);
    if (scaraPrefs.isKey("pass"))  wifiPass    = scaraPrefs.getString("pass", WIFI_DEFAULT_PASS);
    if (scaraPrefs.isKey("mhost")) mqttHost    = scaraPrefs.getString("mhost", MQTT_DEFAULT_HOST);
    if (scaraPrefs.isKey("mport")) mqttPort    = scaraPrefs.getUShort("mport", MQTT_DEFAULT_PORT);
    if (scaraPrefs.isKey("mchan")) mqttChannel = scaraPrefs.getString("mchan", MQTT_DEFAULT_CHANNEL);
    scaraPrefs.end();
}

void sendOtaWebPage() {
    String html = F("<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                    "<title>SCARA Wireless OTA</title><style>body{background:#0b0e14;color:#f1f5f9;font-family:system-ui,sans-serif;"
                    "display:flex;justify-content:center;align-items:center;min-height:100vh;margin:0;padding:16px}"
                    ".card{background:#121721;border:1px solid rgba(255,255,255,.12);border-radius:12px;padding:24px;max-width:440px;width:100%}"
                    "h2{margin:0 0 8px;color:#38bdf8}p{color:#94a3b8;font-size:14px;line-height:1.5}code{color:#34d399}"
                    "input[type=file]{width:100%;margin:14px 0;padding:10px;background:#090c11;border:1px dashed #334155;border-radius:8px;color:#cbd5e1}"
                    "button{width:100%;padding:12px;border:none;border-radius:8px;background:#0284c7;color:#fff;font-weight:700;font-size:15px;cursor:pointer}"
                    "button:hover{background:#0369a1}</style></head><body><div class='card'><h2>SCARA Wireless Firmware Update</h2><p>Role: <code>");
    html += armRoleWelder ? F("Arm 2 (Spot Welder)") : F("Arm 1 (Gripper)");
    html += F("</code><br>IP: <code>");
    html += espIpStr;
    html += F("</code><br>Workcell: <code>");
    html += mqttChannel;
    html += F("</code></p><p>In Arduino IDE click <strong>Sketch -> Export Compiled Binary</strong>, then upload the <code>.ino.bin</code> file below:</p>"
              "<form method='POST' action='/update' enctype='multipart/form-data'>"
              "<input type='file' name='firmware' accept='.bin' required>"
              "<button type='submit'>Flash Firmware Wirelessly</button></form></div></body></html>");
    otaWebServer.send(200, "text/html", html);
}

void startOtaServices() {
    if (WiFi.status() != WL_CONNECTED) return;
    WiFi.localIP().toString().toCharArray(espIpStr, sizeof(espIpStr));
    if (otaInitialized) return;

    const char* host = armRoleWelder ? "scara-arm2" : "scara-arm1";
    ArduinoOTA.setHostname(host);
    if (strlen(OTA_PASSWORD) > 0) {
        ArduinoOTA.setPassword(OTA_PASSWORD);
    }
    ArduinoOTA.onStart([]() {
        emergencyStop(false);
        Serial.println(F("[OTA] ArduinoOTA upload started (motors halted)..."));
    });
    ArduinoOTA.onEnd([]() {
        Serial.println(F("[OTA] Firmware upload complete! Rebooting..."));
    });
    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("[OTA][ERR] Code %u\n", (unsigned)error);
    });
    ArduinoOTA.begin();

    if (MDNS.begin(host)) {
        MDNS.addService("http", "tcp", 80);
    }

    otaWebServer.on("/", HTTP_GET, sendOtaWebPage);
    otaWebServer.on("/update", HTTP_GET, sendOtaWebPage);
    otaWebServer.on("/update", HTTP_POST, []() {
        bool ok = !Update.hasError();
        otaWebServer.sendHeader("Connection", "close");
        otaWebServer.send(ok ? 200 : 500, "text/plain",
                          ok ? "OK! Firmware flashed. ESP32 rebooting..." : "OTA Update FAILED!");
        delay(400);
        if (ok) ESP.restart();
    }, []() {
        HTTPUpload& upload = otaWebServer.upload();
        if (upload.status == UPLOAD_FILE_START) {
            emergencyStop(false);
            Serial.printf("[OTA] Web upload: %s\n", upload.filename.c_str());
            if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                Update.printError(Serial);
            }
        } else if (upload.status == UPLOAD_FILE_WRITE) {
            if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
                Update.printError(Serial);
            }
        } else if (upload.status == UPLOAD_FILE_END) {
            if (Update.end(true)) {
                Serial.printf("[OTA] Web upload OK (%u bytes).\n", upload.totalSize);
            } else {
                Update.printError(Serial);
            }
        }
    });
    otaWebServer.begin();
    otaInitialized = true;
    Serial.printf("[OTA] Ready! Arduino Port: '%s' | Browser: http://%s/update\n", host, espIpStr);
}

void initWifiAndOta() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    const char* host = armRoleWelder ? "scara-arm2" : "scara-arm1";
    WiFi.setHostname(host);

    if (wifiSsid.length() > 0) {
        Serial.printf("[WIFI] Connecting to '%s'...\n", wifiSsid.c_str());
        WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
        unsigned long t0 = millis();
        while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 6000UL) {
            delay(50);
        }
        if (WiFi.status() == WL_CONNECTED) {
            startOtaServices();
            return;
        }
        Serial.println(F("[WIFI] Connect timed out at boot; will retry in background."));
    } else {
        Serial.println(F("[WIFI] No SSID configured (use WIFI <ssid>|<pass> or Web Studio Wi-Fi modal)."));
    }

    // Fallback to Ch1 for offline ESP-NOW when not attached to a router
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
}

void connectMqttNow() {
    if (WiFi.status() != WL_CONNECTED || mqttHost.length() == 0 || mqttChannel.length() == 0) return;
    char cid[40];
    snprintf(cid, sizeof(cid), "scara-%s-%04lX", armRoleWelder ? "arm2" : "arm1", (unsigned long)(millis() & 0xFFFF));
    char subArm[84];
    char subAll[84];
    snprintf(subArm, sizeof(subArm), "scara/%s/arm%d/cmd", mqttChannel.c_str(), armRoleWelder ? 2 : 1);
    snprintf(subAll, sizeof(subAll), "scara/%s/all/cmd", mqttChannel.c_str());
    if (mqttClient.connect(mqttHost.c_str(), mqttPort, cid, subArm, subAll)) {
        Serial.printf("[MQTT] Connected to %s:%u (workcell=%s, arm=%d)\n",
                      mqttHost.c_str(), mqttPort, mqttChannel.c_str(), armRoleWelder ? 2 : 1);
        sendTelemetry(true);
    }
}

void serviceWirelessIdle() {
    unsigned long now = millis();
    if (wifiSsid.length() > 0 && WiFi.status() != WL_CONNECTED) {
        if (now - lastWifiReconnectMs >= 15000UL) {
            lastWifiReconnectMs = now;
            WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
        }
        return;
    }
    if (WiFi.status() == WL_CONNECTED) {
        if (!otaInitialized) {
            startOtaServices();
        } else {
            WiFi.localIP().toString().toCharArray(espIpStr, sizeof(espIpStr));
        }
        ArduinoOTA.handle();
        otaWebServer.handleClient();
        if (!mqttClient.isConnected()) {
            if (now - lastMqttReconnectMs >= 5000UL) {
                lastMqttReconnectMs = now;
                connectMqttNow();
            }
        } else {
            mqttClient.keepAlive();
            if (now - lastIdleMqttBeatMs >= 2000UL) {
                lastIdleMqttBeatMs = now;
                sendTelemetry(false);
            }
        }
    }
}

// ============================================================================
// Multi-Step 4-Axis Motion Sequencer
// ============================================================================
void addSequenceStepInternal(float b, float z, float e, float g, unsigned long dwell, uint16_t weldMs = 0, uint8_t syncFlag = STEP_SYNC_NONE) {
    if (sequenceCount >= MAX_SEQUENCE_STEPS) return;
    sequenceBuffer[sequenceCount].baseDeg    = constrain(b, baseStepper.getMinUnits(), baseStepper.getMaxUnits());
    sequenceBuffer[sequenceCount].zMm        = constrain(z, zStepper.getMinUnits(), zStepper.getMaxUnits());
    sequenceBuffer[sequenceCount].elbowDeg   = constrain(e, 0.0f, 180.0f);
    sequenceBuffer[sequenceCount].gripperDeg = constrain(g, 0.0f, 180.0f);
    sequenceBuffer[sequenceCount].dwellMs    = dwell;
    sequenceBuffer[sequenceCount].weldMs     = (weldMs > 0) ? (uint16_t)constrain((int)weldMs, 10, MAX_WELD_PULSE_MS) : 0;
    sequenceBuffer[sequenceCount].syncFlag   = (syncFlag <= STEP_SYNC_SIG_WAIT) ? syncFlag : STEP_SYNC_NONE;
    sequenceCount++;
}

void loadPresetSequence(uint8_t batteryCount, bool isWelder) {
    activeBatteryCount = constrain(batteryCount, 1, 3);
    armRoleWelder = isWelder;
    sequenceCount = 0;

    // Verified tool-drop-compensated carriage heights (TOOL_DROP = 48.1mm)
    const float Z_PARK         = 240.0f;
    const float Z_TRANSIT      = 238.0f;
    const float Z_BAT_PICK     = 110.0f;
    const float Z_JIG_PLACE    = 100.0f;
    const float Z_NICK_PICK    = 146.1f;
    const float Z_STRIP_PLACE  = 138.1f;
    const float Z_WELD_CONTACT = 140.1f;
    const float Z_WELD_HOVER   = 178.1f;

    if (!isWelder) {
        const float OPEN = 40.0f, GRIP_CELL = 122.0f, GRIP_STRIP = 132.0f;
        const float NICK_B = 220.6f, NICK_E = 31.0f;
        const float JIG_C_B = 115.5f, JIG_C_E = 20.3f;

        float batB[3], batE[3], jigB[3], jigE[3];
        if (activeBatteryCount == 1) {
            batB[0] = 8.0f;   batE[0] = 47.3f;
            jigB[0] = 115.5f; jigE[0] = 20.3f;
        } else if (activeBatteryCount == 2) {
            batB[0] = 5.1f;   batE[0] = 58.5f;  jigB[0] = 109.8f; jigE[0] = 28.0f;
            batB[1] = 9.2f;   batE[1] = 39.1f;  jigB[1] = 121.0f; jigE[1] = 13.4f;
        } else {
            batB[0] = 0.3f;   batE[0] = 71.4f;  jigB[0] = 103.6f; jigE[0] = 36.8f;
            batB[1] = 8.0f;   batE[1] = 47.3f;  jigB[1] = 115.5f; jigE[1] = 20.3f;
            batB[2] = 9.3f;   batE[2] = 34.3f;  jigB[2] = 126.3f; jigE[2] = 7.1f;
        }

        addSequenceStepInternal(DOCK_ARM1_BASE_DEG, DOCK_ARM1_Z_MM, DOCK_ARM1_ELBOW_DEG, OPEN, 180, 0, STEP_SYNC_NONE);
        for (uint8_t i = 0; i < activeBatteryCount; i++) {
            addSequenceStepInternal(batB[i], Z_TRANSIT,   batE[i], OPEN,      120, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(batB[i], Z_BAT_PICK,  batE[i], OPEN,      120, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(batB[i], Z_BAT_PICK,  batE[i], GRIP_CELL, 200, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(batB[i], Z_TRANSIT,   batE[i], GRIP_CELL, 120, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(jigB[i], Z_TRANSIT,   jigE[i], GRIP_CELL, 140, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(jigB[i], Z_JIG_PLACE, jigE[i], GRIP_CELL, 120, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(jigB[i], Z_JIG_PLACE, jigE[i], OPEN,      200, 0, STEP_SYNC_NONE);
            addSequenceStepInternal(jigB[i], Z_TRANSIT,   jigE[i], OPEN,      120, 0, STEP_SYNC_NONE);
        }
        // Nickel Strip + Retract Completely to Dock & Signal Arm 2
        addSequenceStepInternal(NICK_B,  Z_TRANSIT,     NICK_E,  OPEN,       120, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(NICK_B,  Z_NICK_PICK,   NICK_E,  OPEN,       120, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(NICK_B,  Z_NICK_PICK,   NICK_E,  GRIP_STRIP, 200, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(NICK_B,  Z_TRANSIT,     NICK_E,  GRIP_STRIP, 120, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(JIG_C_B, Z_TRANSIT,     JIG_C_E, GRIP_STRIP, 140, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(JIG_C_B, Z_STRIP_PLACE, JIG_C_E, GRIP_STRIP, 140, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(JIG_C_B, Z_STRIP_PLACE, JIG_C_E, OPEN,       200, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(JIG_C_B, Z_TRANSIT,     JIG_C_E, OPEN,       120, 0, STEP_SYNC_NONE);
        addSequenceStepInternal(DOCK_ARM1_BASE_DEG, DOCK_ARM1_Z_MM, DOCK_ARM1_ELBOW_DEG, OPEN, 250, 0, STEP_SYNC_SIG_WAIT);
    } else {
        float spotB[3], spotE[3];
        if (activeBatteryCount == 1) {
            spotB[0] = 93.9f;  spotE[0] = 166.8f;
        } else if (activeBatteryCount == 2) {
            spotB[0] = 97.2f;  spotE[0] = 166.6f;
            spotB[1] = 90.9f;  spotE[1] = 166.6f;
        } else {
            spotB[0] = 100.7f; spotE[0] = 166.0f;
            spotB[1] = 93.9f;  spotE[1] = 166.8f;
            spotB[2] = 88.1f;  spotE[2] = 166.0f;
        }

        // Wait at Dock for Arm 1's HANDOFF_GO before entering Jig
        addSequenceStepInternal(DOCK_ARM2_BASE_DEG, DOCK_ARM2_Z_MM, DOCK_ARM2_ELBOW_DEG, DOCK_ARM2_TOOL_DEG, 200, 0, STEP_SYNC_WAIT_PEER);
        for (uint8_t i = 0; i < activeBatteryCount; i++) {
            float liftZ = (i < activeBatteryCount - 1) ? Z_WELD_HOVER : Z_PARK;
            addSequenceStepInternal(spotB[i], Z_WELD_HOVER,   spotE[i], 70.0f, 150,  0, STEP_SYNC_NONE);
            addSequenceStepInternal(spotB[i], Z_WELD_CONTACT, spotE[i], 90.0f, 450, 60, STEP_SYNC_NONE);
            addSequenceStepInternal(spotB[i], liftZ,          spotE[i], 70.0f, 150,  0, STEP_SYNC_NONE);
        }
        addSequenceStepInternal(DOCK_ARM2_BASE_DEG, DOCK_ARM2_Z_MM, DOCK_ARM2_ELBOW_DEG, DOCK_ARM2_TOOL_DEG, 250, 0, STEP_SYNC_SIGNAL_GO);
    }

    Serial.printf("[PRESET] Loaded %u-battery sequence for %s (%u steps).\n",
                  activeBatteryCount, armRoleWelder ? "Arm 2 (Welder)" : "Arm 1 (Gripper)", sequenceCount);
}

void loadHeaderSequence(bool isWelder) {
    activeBatteryCount = constrain(CALIB_DEFAULT_BATTERY_COUNT, 1, 3);
    armRoleWelder = isWelder;
    sequenceCount = 0;

    const SequenceStep* src = isWelder ? ARM2_CUSTOM_SEQ : ARM1_CUSTOM_SEQ;
    const uint8_t cnt = isWelder ? ARM2_CUSTOM_SEQ_COUNT : ARM1_CUSTOM_SEQ_COUNT;
    for (uint8_t i = 0; i < cnt && i < MAX_SEQUENCE_STEPS; i++) {
        addSequenceStepInternal(src[i].baseDeg, src[i].zMm, src[i].elbowDeg, src[i].gripperDeg, src[i].dwellMs, src[i].weldMs, src[i].syncFlag);
    }
    Serial.printf("[HEADER] Loaded %u steps from CalibSequences.h for %s (rev %lu).\n",
                  sequenceCount, armRoleWelder ? "Arm 2 (Welder)" : "Arm 1 (Gripper)", (unsigned long)CALIB_HEADER_REVISION);
}

void saveConfigAndSequenceToNvs() {
    if (!scaraPrefs.begin("scara_cfg", false)) {
        Serial.println(F("[ERROR] Failed to open ESP32 NVS Preferences!"));
        return;
    }
    scaraPrefs.putUInt("magic",     NVS_MAGIC_V2);
    scaraPrefs.putUInt("hdr_rev",   CALIB_HEADER_REVISION);
    scaraPrefs.putBool("role_weld", armRoleWelder);
    scaraPrefs.putUChar("batt_cnt", activeBatteryCount);
    scaraPrefs.putFloat("b_spu",    baseStepper.getStepsPerUnit());
    scaraPrefs.putFloat("b_max",    baseStepper.getMaxUnits());
    scaraPrefs.putFloat("z_spu",    zStepper.getStepsPerUnit());
    scaraPrefs.putFloat("z_min",    zStepper.getMinUnits());
    scaraPrefs.putFloat("z_max",    zStepper.getMaxUnits());
    scaraPrefs.putBool("b_inv",     baseStepper.isInverted());
    scaraPrefs.putBool("z_inv",     zStepper.isInverted());
    scaraPrefs.putBool("b_lim_nc",  !baseStepper.isLimitActiveLow());
    scaraPrefs.putBool("z_lim_nc",  !zStepper.isLimitActiveLow());
    scaraPrefs.putBool("e_inv",     elbowServo.isInverted());
    scaraPrefs.putBool("g_inv",     gripperServo.isInverted());
    scaraPrefs.putUShort("e_min",   elbowServo.getMinPulseUs());
    scaraPrefs.putUShort("e_max",   elbowServo.getMaxPulseUs());
    scaraPrefs.putFloat("e_off",    elbowServo.getOffsetDeg());
    scaraPrefs.putUShort("g_min",   gripperServo.getMinPulseUs());
    scaraPrefs.putUShort("g_max",   gripperServo.getMaxPulseUs());
    scaraPrefs.putFloat("g_off",    gripperServo.getOffsetDeg());
    scaraPrefs.putBool("weld_hi",   weldActiveHigh);
    scaraPrefs.putBool("auto_home", autoHomeOnBoot);
    scaraPrefs.putUChar("seq_cnt",  sequenceCount);
    if (sequenceCount > 0) {
        scaraPrefs.putBytes("seq_buf", sequenceBuffer, sequenceCount * sizeof(SequenceStep));
    }
    scaraPrefs.end();
    nvsHasSavedData = true;
    Serial.printf("[NVS] Saved DRV8825 config & %u sequence steps to ESP32 flash!\n", sequenceCount);
}

void loadConfigAndSequenceFromNvs() {
    if (!scaraPrefs.begin("scara_cfg", true)) {
        loadHeaderSequence(ARM_ROLE_WELDER);
        return;
    }
    uint32_t magic = scaraPrefs.getUInt("magic", 0);
    uint32_t savedHdrRev = scaraPrefs.getUInt("hdr_rev", 0);
    if (magic != NVS_MAGIC_V2 || savedHdrRev != CALIB_HEADER_REVISION) {
        scaraPrefs.end();
        nvsHasSavedData = false;
        loadHeaderSequence(ARM_ROLE_WELDER);
        return;
    }

    armRoleWelder      = scaraPrefs.getBool("role_weld", ARM_ROLE_WELDER);
    activeBatteryCount = constrain(scaraPrefs.getUChar("batt_cnt", DEFAULT_BATTERY_COUNT), 1, 3);
    float bSpu = scaraPrefs.getFloat("b_spu", BASE_STEPS_PER_DEG);
    float bMax = scaraPrefs.getFloat("b_max", BASE_MAX_DEG);
    float zSpu = scaraPrefs.getFloat("z_spu", Z_STEPS_PER_MM);
    float zMin = scaraPrefs.getFloat("z_min", Z_MIN_MM);
    float zMax = scaraPrefs.getFloat("z_max", Z_MAX_MM);

    baseStepper.configure(bSpu, bMax, BASE_MIN_DEG);
    zStepper.configure(zSpu, zMax, zMin);
    baseStepper.setInvertDir(scaraPrefs.getBool("b_inv", BASE_INVERT_DIR));
    zStepper.setInvertDir(scaraPrefs.getBool("z_inv", Z_INVERT_DIR));
    baseStepper.setLimitActiveLow(!scaraPrefs.getBool("b_lim_nc", !BASE_LIMIT_ACTIVE_LOW));
    zStepper.setLimitActiveLow(!scaraPrefs.getBool("z_lim_nc", !Z_LIMIT_ACTIVE_LOW));

    elbowServo.configureServo(
        scaraPrefs.getBool("e_inv", CALIB_ELBOW_INVERT),
        scaraPrefs.getUShort("e_min", SERVO_MIN_PULSE_US),
        scaraPrefs.getUShort("e_max", SERVO_MAX_PULSE_US),
        scaraPrefs.getFloat("e_off", 0.0f)
    );
    gripperServo.configureServo(
        scaraPrefs.getBool("g_inv", CALIB_GRIPPER_INVERT),
        scaraPrefs.getUShort("g_min", SERVO_MIN_PULSE_US),
        scaraPrefs.getUShort("g_max", SERVO_MAX_PULSE_US),
        scaraPrefs.getFloat("g_off", 0.0f)
    );

    weldActiveHigh = scaraPrefs.getBool("weld_hi", CALIB_WELD_ACTIVE_HIGH);
    autoHomeOnBoot = scaraPrefs.getBool("auto_home", AUTO_HOME_ON_BOOT);
    writeWeldPin(false);

    uint8_t cnt = scaraPrefs.getUChar("seq_cnt", 0);
    if (cnt > MAX_SEQUENCE_STEPS) cnt = MAX_SEQUENCE_STEPS;
    size_t expectedBytes = cnt * sizeof(SequenceStep);
    if (cnt > 0 && scaraPrefs.getBytesLength("seq_buf") == expectedBytes) {
        scaraPrefs.getBytes("seq_buf", sequenceBuffer, expectedBytes);
        sequenceCount = cnt;
    } else {
        sequenceCount = 0;
    }
    scaraPrefs.end();
    nvsHasSavedData = true;
    Serial.printf("[NVS] Restored saved config & %u sequence steps from ESP32 flash.\n", sequenceCount);
}

void factoryResetNvs() {
    if (scaraPrefs.begin("scara_cfg", false)) {
        scaraPrefs.clear();
        scaraPrefs.end();
    }
    nvsHasSavedData = false;
    weldActiveHigh = CALIB_WELD_ACTIVE_HIGH;
    autoHomeOnBoot = AUTO_HOME_ON_BOOT;
    writeWeldPin(false);
    baseStepper.configure(BASE_STEPS_PER_DEG, BASE_MAX_DEG, BASE_MIN_DEG);
    zStepper.configure(Z_STEPS_PER_MM, Z_MAX_MM, Z_MIN_MM);
    baseStepper.setInvertDir(BASE_INVERT_DIR);
    zStepper.setInvertDir(Z_INVERT_DIR);
    baseStepper.setLimitActiveLow(BASE_LIMIT_ACTIVE_LOW);
    zStepper.setLimitActiveLow(Z_LIMIT_ACTIVE_LOW);
    elbowServo.configureServo(CALIB_ELBOW_INVERT, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 0.0f);
    gripperServo.configureServo(CALIB_GRIPPER_INVERT, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 0.0f);
    loadHeaderSequence(ARM_ROLE_WELDER);
    Serial.println(F("[NVS] Factory reset complete. Restored CalibSequences.h defaults."));
}

void startDocking() {
    if (debouncedEstopState) {
        Serial.println(F("[ERROR] Cannot dock: Physical E-STOP is held ACTIVE!"));
        return;
    }
    if (!baseStepper.isHomed() || !zStepper.isHomed()) {
        Serial.println(F("[WARN] Cannot dock: Base and Z steppers must be HOMED first."));
        return;
    }
    softwareEstopLatched = false;
    clearResumeCheckpoint();
    dockPhase = DOCK_LIFT_Z;
    zStepper.moveTo(Z_MAX_MM);
    Serial.println(F("[DOCK] Stage 1: Lifting Z to safe top clearance (240.0 mm)..."));
    sendTelemetry();
}

void updateDocking() {
    if (dockPhase == DOCK_LIFT_Z) {
        if (!zStepper.isMoving()) {
            dockPhase = DOCK_RETRACT_AWAY;
            if (!armRoleWelder) {
                baseStepper.moveTo(DOCK_ARM1_BASE_DEG);
                elbowServo.moveTo(DOCK_ARM1_ELBOW_DEG);
                gripperServo.moveTo(DOCK_ARM1_TOOL_DEG);
            } else {
                baseStepper.moveTo(DOCK_ARM2_BASE_DEG);
                elbowServo.moveTo(DOCK_ARM2_ELBOW_DEG);
                gripperServo.moveTo(DOCK_ARM2_TOOL_DEG);
            }
            Serial.println(F("[DOCK] Stage 2: Folding elbow and swinging away to safe dock..."));
            sendTelemetry();
        }
    } else if (dockPhase == DOCK_RETRACT_AWAY) {
        if (!baseStepper.isMoving() && !zStepper.isMoving() &&
            !elbowServo.isMoving() && !gripperServo.isMoving()) {
            dockPhase = DOCK_IDLE;
            Serial.println(F("[DOCK] Arm retracted and docked safely."));
            sendTelemetry();
        }
    }
}

void startHomeAll(bool dockWhenDone = false) {
    if (debouncedEstopState) {
        Serial.println(F("[ERROR] Cannot home: Physical E-STOP is held ACTIVE!"));
        return;
    }
    softwareEstopLatched = false;
    clearResumeCheckpoint();
    dockPhase = DOCK_IDLE;
    dockAfterHomeAll = dockWhenDone;
    homeAllPhase = HOME_ALL_Z;
    zStepper.startHoming();
    Serial.println(F("[HOME] HOME ALL initiated: Homing Z-Axis UP to top switch, then Base Rotation..."));
    sendTelemetry();
}

void updateHomeAllCoordinator() {
    if (homeAllPhase == HOME_ALL_Z) {
        if (!zStepper.isHoming()) {
            if (zStepper.isHomed()) {
                homeAllPhase = HOME_ALL_BASE;
                baseStepper.startHoming();
                sendTelemetry();
            } else {
                homeAllPhase = HOME_ALL_NONE;
                dockAfterHomeAll = false;
                sendTelemetry();
            }
        }
    } else if (homeAllPhase == HOME_ALL_BASE) {
        if (!baseStepper.isHoming()) {
            homeAllPhase = HOME_ALL_NONE;
            if (baseStepper.isHomed() && zStepper.isHomed()) {
                bootHomingDone = true;
                Serial.println(F("[HOME] HOME ALL complete! Starting positions locked at Z=240.0mm, Base=0.0deg."));
                if (dockAfterHomeAll) {
                    dockAfterHomeAll = false;
                    startDocking();
                    return;
                }
            } else {
                dockAfterHomeAll = false;
            }
            sendTelemetry();
        }
    }
}

void startStep(int idx) {
    if (idx < 0 || idx >= sequenceCount) return;
    currentStepIndex = idx;
    stepPhase = PHASE_MOVING;

    const SequenceStep& s = sequenceBuffer[idx];
    baseStepper.moveTo(s.baseDeg);
    zStepper.moveTo(s.zMm);
    elbowServo.moveTo(s.elbowDeg);
    gripperServo.moveTo(s.gripperDeg);

    Serial.printf("[SEQ] Step %d/%d -> B:%.1fdeg, Z:%.1fmm, E:%.1fdeg, G:%.1fdeg | Dwell:%lums Sync:%u\n",
                  idx + 1, sequenceCount, s.baseDeg, s.zMm, s.elbowDeg, s.gripperDeg, s.dwellMs, s.syncFlag);
    sendTelemetry();
}

void startSequencePlayback(int loops) {
    if (debouncedEstopState) {
        Serial.println(F("[ERROR] Cannot play: Physical E-STOP is held ACTIVE!"));
        return;
    }
    if (sequenceCount == 0) {
        Serial.println(F("[ERROR] Sequence buffer empty! Use SEQ_ADD to record steps."));
        return;
    }
    if (!baseStepper.isHomed() || !zStepper.isHomed()) {
        Serial.println(F("[ERROR] Cannot play sequence: Base and Z steppers must be HOMED first (run HOME or ZERO ALL)."));
        return;
    }
    softwareEstopLatched = false;
    clearResumeCheckpoint();
    dockPhase = DOCK_IDLE;
    dockAfterHomeAll = false;
    peerHandoffReady = false;
    sequenceLoopsRemaining = (loops <= 0) ? -1 : loops;
    isSequenceRunning = true;
    startStep(0);
}

void stopSequencePlayback() {
    isSequenceRunning = false;
    currentStepIndex = -1;
    stepPhase = PHASE_IDLE;
    peerHandoffReady = false;
    clearResumeCheckpoint();
    Serial.println(F("[SEQ] Playback halted."));
    sendTelemetry();
}

void advanceToNextSequenceStep() {
    currentStepIndex++;
    if (currentStepIndex < sequenceCount) {
        startStep(currentStepIndex);
    } else {
        if (sequenceLoopsRemaining > 1) {
            sequenceLoopsRemaining--;
            startStep(0);
        } else if (sequenceLoopsRemaining == -1) {
            startStep(0);
        } else {
            isSequenceRunning = false;
            currentStepIndex = -1;
            stepPhase = PHASE_IDLE;
            Serial.println(F("[SEQ] Sequence execution completed -> ensuring arm is docked safely."));
            startDocking();
        }
    }
}

void updateSequencer() {
    if (!isSequenceRunning || sequenceCount == 0) return;

    if (stepPhase == PHASE_MOVING) {
        if (!baseStepper.isMoving() && !zStepper.isMoving() &&
            !elbowServo.isMoving() && !gripperServo.isMoving()) {
            stepPhase = PHASE_DWELL;
            stepPhaseStartTime = millis();
            const SequenceStep& cur = sequenceBuffer[currentStepIndex];
            if (cur.weldMs > 0) {
                triggerWeldPulse(cur.weldMs);
            }
            if (espNowReady) {
                espNowSendPacket(SYNC_MSG_STEP_REACHED, (uint8_t)(currentStepIndex + 1), sequenceCount, cur.syncFlag, 1);
            }
            Serial.printf("[SYNC] TX STEP_REACHED #%d/%d (flag=%u). Dwell %lu ms.\n",
                          currentStepIndex + 1, sequenceCount, cur.syncFlag, cur.dwellMs);
            sendTelemetry();
        }
    } else if (stepPhase == PHASE_DWELL) {
        const SequenceStep& cur = sequenceBuffer[currentStepIndex];
        if (millis() - stepPhaseStartTime >= cur.dwellMs) {
            if (cur.syncFlag == STEP_SYNC_SIGNAL_GO) {
                espNowSendPacket(SYNC_MSG_HANDOFF_GO, (uint8_t)(currentStepIndex + 1), sequenceCount, cur.syncFlag, 3);
                Serial.println(F("[SYNC] TX HANDOFF_GO -> Peer arm cleared to proceed!"));
                advanceToNextSequenceStep();
            } else if (cur.syncFlag == STEP_SYNC_WAIT_PEER) {
                if (peerHandoffReady) {
                    peerHandoffReady = false;
                    Serial.println(F("[SYNC] Peer HANDOFF_GO already ready -> advancing!"));
                    advanceToNextSequenceStep();
                } else {
                    stepPhase = PHASE_WAIT_SYNC;
                    Serial.println(F("[SYNC] Holding position -> waiting for Peer HANDOFF_GO..."));
                    sendTelemetry();
                }
            } else if (cur.syncFlag == STEP_SYNC_SIG_WAIT) {
                espNowSendPacket(SYNC_MSG_HANDOFF_GO, (uint8_t)(currentStepIndex + 1), sequenceCount, cur.syncFlag, 3);
                if (peerHandoffReady) {
                    peerHandoffReady = false;
                    Serial.println(F("[SYNC] TX HANDOFF_GO + Peer ready -> advancing!"));
                    advanceToNextSequenceStep();
                } else {
                    stepPhase = PHASE_WAIT_SYNC;
                    Serial.println(F("[SYNC] TX HANDOFF_GO -> waiting for Peer to finish & dock..."));
                    sendTelemetry();
                }
            } else {
                advanceToNextSequenceStep();
            }
        }
    } else if (stepPhase == PHASE_WAIT_SYNC) {
        if (peerHandoffReady) {
            peerHandoffReady = false;
            Serial.println(F("[SYNC] Peer HANDOFF_GO received -> resuming sequence!"));
            advanceToNextSequenceStep();
        }
    }
}

void emergencyStop(bool broadcastToPeer) {
    if (isSequenceRunning && currentStepIndex >= 0 && currentStepIndex < sequenceCount) {
        canResumeSequence      = true;
        resumeStepIndex        = currentStepIndex;
        resumeStepPhase        = stepPhase;
        resumeLoopsRemaining   = sequenceLoopsRemaining;
        resumePeerHandoffReady = peerHandoffReady;
    }
    softwareEstopLatched = true;
    writeWeldPin(false);
    weldActive = false;
    homeAllPhase = HOME_ALL_NONE;
    dockPhase = DOCK_IDLE;
    dockAfterHomeAll = false;
    isSequenceRunning = false;
    currentStepIndex = -1;
    stepPhase = PHASE_IDLE;
    peerHandoffReady = false;
    baseStepper.setEnabled(false);
    zStepper.setEnabled(false);
    elbowServo.stop();
    gripperServo.stop();
    if (broadcastToPeer && espNowReady) {
        espNowSendPacket(SYNC_MSG_ESTOP, 0, sequenceCount, 0, 3);
    }
    if (canResumeSequence) {
        Serial.printf("[ALERT] EMERGENCY STOP ACTIVATED at Step %d/%d. Use RESUME to continue.\n",
                      resumeStepIndex + 1, sequenceCount);
    } else {
        Serial.println(F("[ALERT] EMERGENCY STOP ACTIVATED. Stepper coils disabled & welder killed."));
    }
    sendTelemetry(true);
}

void resumeFromEstop(bool broadcastToPeer) {
    if (debouncedEstopState) {
        Serial.printf("[ERROR] Cannot RESUME: Physical E-STOP button (GPIO %d) is still pressed!\n", ESTOP_PIN);
        sendTelemetry(true);
        return;
    }
    softwareEstopLatched = false;
    if (broadcastToPeer && espNowReady) {
        espNowSendPacket(SYNC_MSG_RESUME, (uint8_t)(canResumeSequence ? (resumeStepIndex + 1) : 0), sequenceCount, 0, 3);
    }
    if (canResumeSequence && resumeStepIndex >= 0 && resumeStepIndex < sequenceCount) {
        if (!baseStepper.isHomed() || !zStepper.isHomed()) {
            Serial.println(F("[ERROR] Cannot resume: motors unhomed (run HOME or ZERO ALL first)."));
            sendTelemetry(true);
            return;
        }
        int targetIdx = resumeStepIndex;
        StepPhase targetPhase = resumeStepPhase;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        sequenceLoopsRemaining = resumeLoopsRemaining;
        peerHandoffReady = resumePeerHandoffReady;
        canResumeSequence = false;
        resumeStepIndex = -1;
        resumeStepPhase = PHASE_IDLE;
        isSequenceRunning = true;
        if (targetPhase == PHASE_WAIT_SYNC) {
            currentStepIndex = targetIdx;
            stepPhase = PHASE_WAIT_SYNC;
            Serial.printf("[SEQ] RESUMED at Step %d/%d (waiting for peer handoff)...\n", targetIdx + 1, sequenceCount);
            sendTelemetry(true);
        } else {
            Serial.printf("[SEQ] RESUMED at Step %d/%d -> re-approaching target...\n", targetIdx + 1, sequenceCount);
            startStep(targetIdx);
        }
    } else {
        clearResumeCheckpoint();
        Serial.println(F("[INFO] E-STOP cleared. Ready."));
        sendTelemetry(true);
    }
}

// ============================================================================
// Telemetry & Hardware Diagnostics
// ============================================================================
unsigned long lastTelemetryStreamTime = 0;
const unsigned long TELEMETRY_STREAM_INTERVAL_MS = 250;

void sendTelemetry(bool force) {
    unsigned long nowMs = millis();
    bool serialOk = !(!force && (baseStepper.isMoving() || zStepper.isMoving()) && Serial.availableForWrite() < 768);
    bool mqttOk = mqttClient.isConnected() && (force || (nowMs - lastMqttTelMs >= 250UL));
    if (!serialOk && !mqttOk) return;

    static char telJson[1024];
    snprintf(
        telJson, sizeof(telJson),
        "{\"base\":%.2f,\"base_target\":%.2f,\"base_steps\":%ld,\"base_steps_home\":%ld,\"base_spd\":%.1f,\"base_mov\":%s,\"base_homed\":%s,\"base_homing\":%s,\"base_lim\":%s,\"b_lim_nc\":%s,\"base_max\":%.1f,\"base_spu\":%.4f,\"b_inv\":%s,"
        "\"z\":%.2f,\"z_target\":%.2f,\"z_steps\":%ld,\"z_steps_home\":%ld,\"z_spd\":%.1f,\"z_mov\":%s,\"z_homed\":%s,\"z_homing\":%s,\"z_lim\":%s,\"z_lim_nc\":%s,\"z_min\":%.1f,\"z_max\":%.1f,\"z_home_pos\":%.1f,\"z_spu\":%.4f,\"z_inv\":%s,"
        "\"elbow\":%.1f,\"elbow_target\":%.1f,\"elbow_spd\":%.1f,\"e_mov\":%s,\"e_inv\":%s,"
        "\"gripper\":%.1f,\"gripper_target\":%.1f,\"gripper_spd\":%.1f,\"g_mov\":%s,\"g_inv\":%s,"
        "\"en\":%s,\"weld_active\":%s,\"weld_hi\":%s,\"auto_home\":%s,\"estop\":%s,\"estop_sw\":%s,\"can_resume\":%s,\"resume_step\":%d,"
        "\"espnow_ok\":%s,\"peer_online\":%s,\"peer_step\":%u,\"sync_wait\":%s,\"mac\":\"%s\",\"ip\":\"%s\",\"wifi_ok\":%s,\"mqtt_ok\":%s,"
        "\"role\":%d,\"batt_count\":%u,\"nvs_saved\":%s,\"docking\":%s,\"boot_homed\":%s,\"seq_run\":%s,\"seq_step\":%d,\"seq_total\":%d}",
        baseStepper.getCurrentUnits(),
        baseStepper.getTargetUnits(),
        baseStepper.getCurrentSteps(),
        baseStepper.getStepsFromHome(),
        baseStepper.getSpeed(),
        baseStepper.isMoving() ? "true" : "false",
        baseStepper.isHomed() ? "true" : "false",
        baseStepper.isHoming() ? "true" : "false",
        baseStepper.getLimitState() ? "true" : "false",
        baseStepper.isLimitActiveLow() ? "false" : "true",
        baseStepper.getMaxUnits(),
        baseStepper.getStepsPerUnit(),
        baseStepper.isInverted() ? "true" : "false",
        zStepper.getCurrentUnits(),
        zStepper.getTargetUnits(),
        zStepper.getCurrentSteps(),
        zStepper.getStepsFromHome(),
        zStepper.getSpeed(),
        zStepper.isMoving() ? "true" : "false",
        zStepper.isHomed() ? "true" : "false",
        zStepper.isHoming() ? "true" : "false",
        zStepper.getLimitState() ? "true" : "false",
        zStepper.isLimitActiveLow() ? "false" : "true",
        zStepper.getMinUnits(),
        zStepper.getMaxUnits(),
        zStepper.getHomePosUnits(),
        zStepper.getStepsPerUnit(),
        zStepper.isInverted() ? "true" : "false",
        elbowServo.getCurrentAngle(),
        elbowServo.getTargetAngle(),
        elbowServo.getSpeed(),
        elbowServo.isMoving() ? "true" : "false",
        elbowServo.isInverted() ? "true" : "false",
        gripperServo.getCurrentAngle(),
        gripperServo.getTargetAngle(),
        gripperServo.getSpeed(),
        gripperServo.isMoving() ? "true" : "false",
        gripperServo.isInverted() ? "true" : "false",
        (baseStepper.isEnabled() || zStepper.isEnabled()) ? "true" : "false",
        weldActive ? "true" : "false",
        weldActiveHigh ? "true" : "false",
        autoHomeOnBoot ? "true" : "false",
        debouncedEstopState ? "true" : "false",
        softwareEstopLatched ? "true" : "false",
        canResumeSequence ? "true" : "false",
        canResumeSequence ? (resumeStepIndex + 1) : 0,
        espNowReady ? "true" : "false",
        isPeerOnline() ? "true" : "false",
        peerLastStep,
        (isSequenceRunning && stepPhase == PHASE_WAIT_SYNC) ? "true" : "false",
        espMacStr,
        espIpStr,
        (WiFi.status() == WL_CONNECTED) ? "true" : "false",
        mqttClient.isConnected() ? "true" : "false",
        armRoleWelder ? 2 : 1,
        activeBatteryCount,
        nvsHasSavedData ? "true" : "false",
        (dockPhase != DOCK_IDLE) ? "true" : "false",
        bootHomingDone ? "true" : "false",
        isSequenceRunning ? "true" : "false",
        currentStepIndex + 1,
        sequenceCount
    );

    if (serialOk) {
        Serial.printf("[TELEMETRY] %s\n", telJson);
    }
    if (mqttOk) {
        char telTopic[84];
        snprintf(telTopic, sizeof(telTopic), "scara/%s/arm%d/tel", mqttChannel.c_str(), armRoleWelder ? 2 : 1);
        mqttClient.publish(telTopic, telJson);
        lastMqttTelMs = nowMs;
    }
}

void printDiagReport() {
    Serial.println(F("\n================ HARDWARE BRING-UP DIAGNOSIS ================"));
    Serial.printf("Role: Arm %d (%s) | MAC: %s\n", armRoleWelder ? 2 : 1, armRoleWelder ? "Spot Welder" : "Gripper", espMacStr);
    Serial.printf("Base DRV8825 : STEP=%d DIR=%d EN=%d LIM=%d (%s) | %.4f stp/deg | Inv=%d | Lim=%s\n",
                  BASE_STEP_PIN, BASE_DIR_PIN, BASE_EN_PIN, BASE_LIMIT_PIN,
                  baseStepper.isLimitActiveLow() ? "NO" : "NC",
                  baseStepper.getStepsPerUnit(), baseStepper.isInverted(),
                  baseStepper.getLimitState() ? "TRIGGERED" : "OPEN");
    Serial.printf("Z    DRV8825 : STEP=%d DIR=%d EN=%d LIM=%d (%s) | %.4f stp/mm  | Inv=%d | Lim=%s\n",
                  Z_STEP_PIN, Z_DIR_PIN, Z_EN_PIN, Z_LIMIT_PIN,
                  zStepper.isLimitActiveLow() ? "NO" : "NC",
                  zStepper.getStepsPerUnit(), zStepper.isInverted(),
                  zStepper.getLimitState() ? "TRIGGERED" : "OPEN");
    Serial.printf("Elbow Servo  : GPIO=%d | Inv=%d | Range=%u..%uus | Offset=%.1fdeg\n",
                  ELBOW_PIN, elbowServo.isInverted(), elbowServo.getMinPulseUs(), elbowServo.getMaxPulseUs(), elbowServo.getOffsetDeg());
    Serial.printf("Tool  Servo  : GPIO=%d | Inv=%d | Range=%u..%uus | Offset=%.1fdeg\n",
                  GRIPPER_PIN, gripperServo.isInverted(), gripperServo.getMinPulseUs(), gripperServo.getMaxPulseUs(), gripperServo.getOffsetDeg());
    Serial.printf("Welder Pin   : GPIO=%d (%s) | E-STOP GPIO=%d (NO-to-GND ISR: %s)\n",
                  WELD_TRIGGER_PIN, weldActiveHigh ? "ACTIVE-HIGH" : "ACTIVE-LOW",
                  ESTOP_PIN, ENABLE_HARDWARE_ESTOP ? (debouncedEstopState ? "PRESSED!" : "OK") : "IGNORED");
    Serial.printf("AutoHomeBoot : %s | NVS: %s | ESP-NOW: %s | Peer: %s (step=%u/%u)\n",
                  autoHomeOnBoot ? "ON" : "OFF (Safe Bring-Up)",
                  nvsHasSavedData ? "SAVED" : "DEFAULT",
                  espNowReady ? "READY" : "OFFLINE",
                  isPeerOnline() ? "ONLINE" : "WAITING", peerLastStep, peerLastTotal);
    Serial.printf("Wi-Fi / OTA  : %s (IP=%s) | MQTT: %s (%s:%u chan=%s) | http://%s/update\n",
                  (WiFi.status() == WL_CONNECTED) ? "CONNECTED" : "OFFLINE", espIpStr,
                  mqttClient.isConnected() ? "CONNECTED" : "OFFLINE",
                  mqttHost.c_str(), mqttPort, mqttChannel.c_str(), espIpStr);
    Serial.println(F("Tips: Press each limit switch by hand & run DIAG/STATUS to confirm TRIG."));
    Serial.println(F("=============================================================\n"));
    sendTelemetry();
}

void printStatus() {
    Serial.println(F("\n--- 4-Axis Hybrid SCARA Controller Status ---"));
    Serial.printf("Base (DRV8825) : %.2f deg (%ld steps, inv=%d) | Homed: %s | Limit: %s\n",
                  baseStepper.getCurrentUnits(), baseStepper.getCurrentSteps(), baseStepper.isInverted(),
                  baseStepper.isHomed() ? "YES" : "NO", baseStepper.getLimitState() ? "TRIGGERED" : "OPEN");
    Serial.printf("Z-Axis (DRV8825): %.2f mm (%ld stp top, inv=%d) | Homed: %s | Top Limit: %s\n",
                  zStepper.getCurrentUnits(), zStepper.getStepsFromHome(), zStepper.isInverted(),
                  zStepper.isHomed() ? "YES" : "NO", zStepper.getLimitState() ? "TRIGGERED" : "OPEN");
    Serial.printf("Elbow / Tool   : E=%.1fdeg (inv=%d) | G=%.1fdeg (inv=%d)\n",
                  elbowServo.getCurrentAngle(), elbowServo.isInverted(),
                  gripperServo.getCurrentAngle(), gripperServo.isInverted());
    Serial.printf("ESP-NOW Sync   : %s | Peer: %s (step=%u/%u) | Seq: %s (%d/%d)\n",
                  espNowReady ? "READY" : "OFF",
                  isPeerOnline() ? "ONLINE" : "NONE", peerLastStep, peerLastTotal,
                  isSequenceRunning ? (stepPhase == PHASE_WAIT_SYNC ? "WAIT_SYNC" : "RUNNING") : "IDLE",
                  currentStepIndex + 1, sequenceCount);
    Serial.println(F("---------------------------------------------\n"));
    sendTelemetry();
}

void printHelp() {
    Serial.println(F("\n=================================================================="));
    Serial.println(F("   ESP32 4-Axis SCARA Controller (DRV8825 + Servo + ESP-NOW Sync)"));
    Serial.println(F("=================================================================="));
    Serial.println(F("Motion: B <deg> [spd] | Z <mm> [spd] | E <deg> | G <deg> | JOG B|Z <d> | JOG_RAW B|Z <d> [spd] | HOLD Z"));
    Serial.println(F("Home/Safety: HOME | HOME B | HOME Z | DOCK | ZERO ALL | ENABLE 1|0 | STOP | RESUME"));
    Serial.println(F("Config: CFG BASE <spu> <max> | CFG Z <spu> <max> [min]"));
    Serial.println(F("        CFG INV <B|Z|E|G> <0|1> | CFG SERVO <E|G> <minUs> <maxUs> [off]"));
    Serial.println(F("        CFG WELD_POL <1|0> | CFG AUTOHOME <0|1> | CFG LIM_NC <B|Z> <0|1> | DIAG | WELD <ms>"));
    Serial.println(F("Seq/Sync: SEQ_ADD <b> <z> <e> <g> <dwell> [weldMs] [syncFlag]"));
    Serial.println(F("          SEQ_PLAY [loops] | SEQ_STOP | SEQ_CLEAR | SEQ_LIST | SEQ_SAVE"));
    Serial.println(F("          PRESET <1|2|3> | ROLE <1|2> | DUAL_START [1|2|3] | SYNC_GO"));
    Serial.println(F("Wireless: WIFI <ssid>|<pass> | MQTT <host> <port> <channel> | NET_INFO"));
    Serial.println(F("==================================================================\n"));
}

// ============================================================================
// Non-Blocking Serial Command Processor
// ============================================================================
static char rxBuf[160];
static size_t rxLen = 0;

void handleSerialCommand(const char* rawLine) {
    String line(rawLine);
    line.trim();
    if (line.length() == 0) return;

    String upper = line;
    upper.toUpperCase();

    if (upper == "HELP" || upper == "?") {
        printHelp();
    } else if (upper == "STATUS") {
        printStatus();
    } else if (upper == "DIAG") {
        printDiagReport();
    } else if (upper == "HOLD Z" || upper == "STOP Z") {
        homeAllPhase = HOME_ALL_NONE;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        stopSequencePlayback();
        zStepper.stop();
        Serial.println(F("[HOLD] Z-Axis halted (coils holding)."));
        sendTelemetry();
    } else if (upper == "HOLD B" || upper == "STOP B") {
        homeAllPhase = HOME_ALL_NONE;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        stopSequencePlayback();
        baseStepper.stop();
        Serial.println(F("[HOLD] Base halted (coils holding)."));
        sendTelemetry();
    } else if (upper == "HOLD ALL") {
        homeAllPhase = HOME_ALL_NONE;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        stopSequencePlayback();
        baseStepper.stop();
        zStepper.stop();
        Serial.println(F("[HOLD] Base & Z halted (coils holding)."));
        sendTelemetry();
    } else if (upper == "STOP") {
        emergencyStop(true);
    } else if (upper == "RESUME" || upper == "DUAL_RESUME") {
        resumeFromEstop(true);
    } else if (upper == "CLEAR_ESTOP") {
        if (debouncedEstopState) {
            Serial.printf("[ERROR] Physical E-STOP (GPIO %d) is still pressed!\n", ESTOP_PIN);
        } else {
            softwareEstopLatched = false;
            Serial.println(F("[INFO] Software E-STOP cleared."));
        }
        sendTelemetry(true);
    } else if (upper == "SYNC_GO") {
        peerHandoffReady = true;
        if (espNowReady) {
            espNowSendPacket(SYNC_MSG_HANDOFF_GO, (uint8_t)(currentStepIndex + 1), sequenceCount, STEP_SYNC_SIGNAL_GO, 3);
        }
        Serial.println(F("[SYNC] Manual HANDOFF_GO triggered (local + ESP-NOW broadcast)."));
        sendTelemetry();
    } else if (upper.startsWith("DUAL_START")) {
        int b = (upper.length() > 10) ? line.substring(11).toInt() : activeBatteryCount;
        uint8_t reqBatt = (b >= 1 && b <= 3) ? (uint8_t)b : activeBatteryCount;
        if (!nvsHasSavedData && reqBatt != activeBatteryCount) {
            loadPresetSequence(reqBatt, armRoleWelder);
        }
        if (espNowReady) {
            espNowSendPacket(SYNC_MSG_CYCLE_START, 0, sequenceCount, 0, 3);
        }
        Serial.printf("[SYNC] TX DUAL_START (%u batteries) -> starting synchronized cycle!\n", reqBatt);
        startSequencePlayback(1);
    } else if (upper == "HOME" || upper == "HOME ALL") {
        stopSequencePlayback();
        startHomeAll(false);
    } else if (upper == "DOCK") {
        stopSequencePlayback();
        startDocking();
    } else if (upper == "HOME B") {
        homeAllPhase = HOME_ALL_NONE;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        stopSequencePlayback();
        baseStepper.startHoming();
        sendTelemetry();
    } else if (upper == "HOME Z") {
        homeAllPhase = HOME_ALL_NONE;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        stopSequencePlayback();
        zStepper.startHoming();
        sendTelemetry();
    } else if (upper == "ZERO B") {
        homeAllPhase = HOME_ALL_NONE;
        baseStepper.markZeroHere();
        sendTelemetry();
    } else if (upper == "ZERO Z") {
        homeAllPhase = HOME_ALL_NONE;
        zStepper.markZeroHere();
        sendTelemetry();
    } else if (upper == "ZERO ALL") {
        homeAllPhase = HOME_ALL_NONE;
        if (!debouncedEstopState) softwareEstopLatched = false;
        clearResumeCheckpoint();
        baseStepper.markZeroHere();
        zStepper.markZeroHere();
        sendTelemetry();
    } else if (upper.startsWith("ENABLE ")) {
        int val = line.substring(7).toInt();
        bool en = (val != 0);
        baseStepper.setEnabled(en);
        zStepper.setEnabled(en);
        Serial.printf("[STEPPER] Coils %s.\n", en ? "ENABLED" : "RELEASED");
        sendTelemetry();
    } else if (upper.startsWith("B ")) {
        if (!debouncedEstopState) softwareEstopLatched = false;
        int spIdx = line.indexOf(' ', 2);
        float deg = (spIdx > 0) ? line.substring(2, spIdx).toFloat() : line.substring(2).toFloat();
        float spd = (spIdx > 0) ? line.substring(spIdx + 1).toFloat() : -1.0f;
        if (baseStepper.moveTo(deg, spd)) {
            Serial.printf("[ACTION] Moving Base to %.2f deg (Speed: %.1f deg/s)\n",
                          baseStepper.getTargetUnits(), baseStepper.getSpeed());
        }
        sendTelemetry();
    } else if (upper.startsWith("Z ")) {
        if (!debouncedEstopState) softwareEstopLatched = false;
        int spIdx = line.indexOf(' ', 2);
        float mm = (spIdx > 0) ? line.substring(2, spIdx).toFloat() : line.substring(2).toFloat();
        float spd = (spIdx > 0) ? line.substring(spIdx + 1).toFloat() : -1.0f;
        if (zStepper.moveTo(mm, spd)) {
            Serial.printf("[ACTION] Moving Z-Axis to %.2f mm (Speed: %.1f mm/s)\n",
                          zStepper.getTargetUnits(), zStepper.getSpeed());
        }
        sendTelemetry();
    } else if (upper.startsWith("E ")) {
        int spIdx = line.indexOf(' ', 2);
        float angle = (spIdx > 0) ? line.substring(2, spIdx).toFloat() : line.substring(2).toFloat();
        float speed = (spIdx > 0) ? line.substring(spIdx + 1).toFloat() : -1.0f;
        elbowServo.moveTo(angle, speed);
        Serial.printf("[ACTION] Moving Elbow to %.1f deg (Speed: %.1f)\n", angle, elbowServo.getSpeed());
        sendTelemetry();
    } else if (upper.startsWith("G ")) {
        int spIdx = line.indexOf(' ', 2);
        float angle = (spIdx > 0) ? line.substring(2, spIdx).toFloat() : line.substring(2).toFloat();
        float speed = (spIdx > 0) ? line.substring(spIdx + 1).toFloat() : -1.0f;
        gripperServo.moveTo(angle, speed);
        Serial.printf("[ACTION] Moving Gripper to %.1f deg (Speed: %.1f)\n", angle, gripperServo.getSpeed());
        sendTelemetry();
    } else if (upper.startsWith("JOG_RAW ")) {
        if (!debouncedEstopState) softwareEstopLatched = false;
        homeAllPhase = HOME_ALL_NONE;
        dockPhase = DOCK_IDLE;
        dockAfterHomeAll = false;
        stopSequencePlayback();
        char buf[96];
        line.substring(8).toCharArray(buf, sizeof(buf));
        char* axisTok = strtok(buf, " ");
        char* deltaTok = strtok(NULL, " ");
        char* spdTok = strtok(NULL, " ");
        if (axisTok && deltaTok) {
            float delta = atof(deltaTok);
            float spd = spdTok ? atof(spdTok) : -1.0f;
            if (toupper(axisTok[0]) == 'B') {
                baseStepper.jogRawBy(delta, spd);
                Serial.printf("[JOG_RAW] Base %+.2f deg (no soft limit)\n", delta);
            } else if (toupper(axisTok[0]) == 'Z') {
                zStepper.jogRawBy(delta, spd);
                Serial.printf("[JOG_RAW] Z-Axis %+.2f mm (no soft limit)\n", delta);
            }
            sendTelemetry();
        }
    } else if (upper.startsWith("JOG ")) {
        if (!debouncedEstopState) softwareEstopLatched = false;
        char buf[96];
        line.substring(4).toCharArray(buf, sizeof(buf));
        char* axisTok = strtok(buf, " ");
        char* deltaTok = strtok(NULL, " ");
        char* spdTok = strtok(NULL, " ");
        if (axisTok && deltaTok) {
            float delta = atof(deltaTok);
            float spd = spdTok ? atof(spdTok) : -1.0f;
            if (toupper(axisTok[0]) == 'B') {
                baseStepper.jogBy(delta, spd);
                Serial.printf("[JOG] Base %+.2f deg\n", delta);
            } else if (toupper(axisTok[0]) == 'Z') {
                zStepper.jogBy(delta, spd);
                Serial.printf("[JOG] Z-Axis %+.2f mm\n", delta);
            }
            sendTelemetry();
        }
    } else if (upper.startsWith("WELD")) {
        unsigned long ms = (upper.length() > 5) ? (unsigned long)line.substring(5).toInt() : 60UL;
        triggerWeldPulse(ms);
        sendTelemetry();
    } else if (upper.startsWith("CFG ")) {
        char buf[112];
        line.substring(4).toCharArray(buf, sizeof(buf));
        char* subTok = strtok(buf, " ");
        if (!subTok) return;

        if (strcasecmp(subTok, "INV") == 0) {
            char* axTok  = strtok(NULL, " ");
            char* valTok = strtok(NULL, " ");
            if (axTok && valTok) {
                bool inv = (atoi(valTok) != 0);
                char ax = (char)toupper(axTok[0]);
                if (ax == 'B')      baseStepper.setInvertDir(inv);
                else if (ax == 'Z') zStepper.setInvertDir(inv);
                else if (ax == 'E') elbowServo.setInvert(inv);
                else if (ax == 'G') gripperServo.setInvert(inv);
                Serial.printf("[CFG] Invert %c = %d\n", ax, inv ? 1 : 0);
                sendTelemetry();
            }
        } else if (strcasecmp(subTok, "LIM_NC") == 0) {
            char* axTok  = strtok(NULL, " ");
            char* valTok = strtok(NULL, " ");
            if (axTok && valTok) {
                bool isNc = (atoi(valTok) != 0);
                char ax = (char)toupper(axTok[0]);
                if (ax == 'B')      baseStepper.setLimitActiveLow(!isNc);
                else if (ax == 'Z') zStepper.setLimitActiveLow(!isNc);
                Serial.printf("[CFG] Limit %c mode = %s\n", ax, isNc ? "NC (HIGH=trig)" : "NO (LOW=trig)");
                sendTelemetry(true);
            }
        } else if (strcasecmp(subTok, "SERVO") == 0) {
            char* axTok  = strtok(NULL, " ");
            char* minTok = strtok(NULL, " ");
            char* maxTok = strtok(NULL, " ");
            char* offTok = strtok(NULL, " ");
            if (axTok && minTok && maxTok) {
                uint16_t minUs = (uint16_t)atoi(minTok);
                uint16_t maxUs = (uint16_t)atoi(maxTok);
                float offDeg = offTok ? atof(offTok) : 0.0f;
                if (toupper(axTok[0]) == 'E') {
                    elbowServo.configureServo(elbowServo.isInverted(), minUs, maxUs, offDeg);
                } else if (toupper(axTok[0]) == 'G') {
                    gripperServo.configureServo(gripperServo.isInverted(), minUs, maxUs, offDeg);
                }
                Serial.printf("[CFG] Servo %c PWM=%u..%uus offset=%.1fdeg\n", toupper(axTok[0]), minUs, maxUs, offDeg);
                sendTelemetry();
            }
        } else if (strcasecmp(subTok, "WELD_POL") == 0) {
            char* valTok = strtok(NULL, " ");
            if (valTok) {
                weldActiveHigh = (atoi(valTok) != 0);
                if (!weldActive) writeWeldPin(false);
                Serial.printf("[CFG] Welder Trigger Polarity = %s\n", weldActiveHigh ? "ACTIVE-HIGH" : "ACTIVE-LOW");
                sendTelemetry();
            }
        } else if (strcasecmp(subTok, "AUTOHOME") == 0) {
            char* valTok = strtok(NULL, " ");
            if (valTok) {
                autoHomeOnBoot = (atoi(valTok) != 0);
                Serial.printf("[CFG] Auto-Home on Boot = %s\n", autoHomeOnBoot ? "ON" : "OFF");
                sendTelemetry();
            }
        } else {
            char* spuTok = strtok(NULL, " ");
            char* maxTok = strtok(NULL, " ");
            char* minTok = strtok(NULL, " ");
            if (spuTok) {
                float spu = atof(spuTok);
                float maxU = maxTok ? atof(maxTok) : -1.0f;
                float minU = minTok ? atof(minTok) : -1.0f;
                if (strcasecmp(subTok, "BASE") == 0 || toupper(subTok[0]) == 'B') {
                    baseStepper.configure(spu, maxU, minU);
                    Serial.printf("[CFG] Base steps/deg=%.4f, range=%.1f..%.1f deg\n",
                                  baseStepper.getStepsPerUnit(), baseStepper.getMinUnits(), baseStepper.getMaxUnits());
                } else if (toupper(subTok[0]) == 'Z') {
                    zStepper.configure(spu, maxU, minU);
                    Serial.printf("[CFG] Z steps/mm=%.4f, range=%.1f..%.1f mm\n",
                                  zStepper.getStepsPerUnit(), zStepper.getMinUnits(), zStepper.getMaxUnits());
                }
                sendTelemetry();
            }
        }
    } else if (upper.startsWith("SEQ_ADD ")) {
        if (sequenceCount >= MAX_SEQUENCE_STEPS) {
            Serial.printf("[ERROR] Sequence buffer full (max %d steps)!\n", MAX_SEQUENCE_STEPS);
            return;
        }
        char buf[128];
        line.substring(8).toCharArray(buf, sizeof(buf));
        char* tB = strtok(buf, " ");
        char* tZ = strtok(NULL, " ");
        char* tE = strtok(NULL, " ");
        char* tG = strtok(NULL, " ");
        char* tD = strtok(NULL, " ");
        char* tW = strtok(NULL, " ");
        char* tS = strtok(NULL, " ");

        float b = tB ? constrain(atof(tB), baseStepper.getMinUnits(), baseStepper.getMaxUnits()) : 0.0f;
        float z = tZ ? constrain(atof(tZ), zStepper.getMinUnits(), zStepper.getMaxUnits()) : zStepper.getHomePosUnits();
        float e = tE ? constrain(atof(tE), 0.0f, 180.0f) : 90.0f;
        float g = tG ? constrain(atof(tG), 0.0f, 180.0f) : 90.0f;
        unsigned long dwell = tD ? (unsigned long)atol(tD) : 500UL;
        uint16_t weldMs = tW ? (uint16_t)atol(tW) : 0;
        uint8_t syncFlag = tS ? (uint8_t)atoi(tS) : 0;

        addSequenceStepInternal(b, z, e, g, dwell, weldMs, syncFlag);

        Serial.printf("[SEQ] Added Step %d: B:%.1f, Z:%.1f, E:%.1f, G:%.1f | Dwell:%lums Weld:%ums Sync:%u\n",
                      sequenceCount, b, z, e, g, dwell, weldMs, syncFlag);
        sendTelemetry();
    } else if (upper.startsWith("PRESET ")) {
        stopSequencePlayback();
        uint8_t cnt = (uint8_t)line.substring(7).toInt();
        loadPresetSequence(cnt, armRoleWelder);
        sendTelemetry();
    } else if (upper.startsWith("ROLE ")) {
        stopSequencePlayback();
        int r = line.substring(5).toInt();
        lastPeerNonce = 0;
        lastHeartbeatTxMs = 0;
        loadPresetSequence(activeBatteryCount, (r == 2));
        mqttClient.disconnect();
        connectMqttNow();
        sendTelemetry(true);
    } else if (upper.startsWith("WIFI ")) {
        String rest = line.substring(5);
        int sep = rest.indexOf('|');
        if (sep < 0) sep = rest.indexOf(' ');
        if (sep > 0) {
            wifiSsid = rest.substring(0, sep);
            wifiPass = rest.substring(sep + 1);
            wifiSsid.trim();
        } else {
            wifiSsid = rest;
            wifiSsid.trim();
            wifiPass = "";
        }
        saveNetConfigToNvs();
        mqttClient.disconnect();
        WiFi.disconnect(false);
        initWifiAndOta();
        connectMqttNow();
        sendTelemetry(true);
    } else if (upper.startsWith("MQTT ")) {
        char buf[140];
        line.substring(5).toCharArray(buf, sizeof(buf));
        char* tHost = strtok(buf, " ");
        char* tPort = strtok(NULL, " ");
        char* tChan = strtok(NULL, " ");
        if (tHost && strlen(tHost) > 0) mqttHost = String(tHost);
        if (tPort && atoi(tPort) > 0) mqttPort = (uint16_t)atoi(tPort);
        if (tChan && strlen(tChan) > 0) mqttChannel = String(tChan);
        saveNetConfigToNvs();
        mqttClient.disconnect();
        connectMqttNow();
        sendTelemetry(true);
    } else if (upper == "NET_INFO") {
        Serial.printf("[NET] Wi-Fi: %s (SSID='%s', IP=%s, Host='%s.local')\n",
                      (WiFi.status() == WL_CONNECTED) ? "CONNECTED" : "OFFLINE",
                      wifiSsid.c_str(), espIpStr, armRoleWelder ? "scara-arm2" : "scara-arm1");
        Serial.printf("[NET] MQTT : %s (%s:%u, channel='%s')\n",
                      mqttClient.isConnected() ? "CONNECTED" : "OFFLINE",
                      mqttHost.c_str(), mqttPort, mqttChannel.c_str());
        Serial.printf("[NET] OTA  : http://%s/update\n", espIpStr);
        sendTelemetry(true);
    } else if (upper == "SEQ_SAVE") {
        saveConfigAndSequenceToNvs();
        sendTelemetry();
    } else if (upper == "SEQ_FACTORY_RESET") {
        stopSequencePlayback();
        factoryResetNvs();
        sendTelemetry();
    } else if (upper.startsWith("SEQ_PLAY")) {
        int loops = 1;
        if (upper.length() > 8) {
            loops = upper.substring(8).toInt();
        }
        startSequencePlayback(loops);
    } else if (upper == "SEQ_STOP") {
        stopSequencePlayback();
    } else if (upper == "SEQ_CLEAR") {
        stopSequencePlayback();
        sequenceCount = 0;
        Serial.println(F("[SEQ] Sequence buffer cleared."));
        sendTelemetry();
    } else if (upper == "SEQ_LIST") {
        Serial.printf("[SEQ] Buffer contains %d steps:\n", sequenceCount);
        for (int i = 0; i < sequenceCount; i++) {
            const SequenceStep& s = sequenceBuffer[i];
            Serial.printf("  [%d] Base:%.1f | Z:%.1f | Elbow:%.1f | Tool:%.1f | Dwell:%lu | Weld:%u | Sync:%u\n",
                          i + 1, s.baseDeg, s.zMm, s.elbowDeg, s.gripperDeg, s.dwellMs, s.weldMs, s.syncFlag);
        }
    } else {
        Serial.printf("[ERROR] Unknown command: '%s'. Type HELP or ? for commands.\n", line.c_str());
    }
}

void processSerialInput() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            rxBuf[rxLen] = '\0';
            if (rxLen > 0) {
                handleSerialCommand(rxBuf);
            }
            rxLen = 0;
        } else if (rxLen < sizeof(rxBuf) - 1) {
            rxBuf[rxLen++] = c;
        }
    }
}

// ============================================================================
// Arduino setup() & loop()
// ============================================================================
void setup() {
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
    delay(500);

    Serial.println(F("\n========================================================"));
    Serial.println(F(" Booting ESP32 4-Axis SCARA (DRV8825 + ESP-NOW Sync) "));
    Serial.println(F("========================================================"));

    pinMode(WELD_TRIGGER_PIN, OUTPUT);
    writeWeldPin(false);

#if ENABLE_HARDWARE_ESTOP
#if (ESTOP_PIN >= 34)
    pinMode(ESTOP_PIN, INPUT); // GPIOs 34-39 have no internal pull-up (external 10k R_ESTOP on Power PCB)
#else
    pinMode(ESTOP_PIN, INPUT_PULLUP);
#endif
    rawEstopState = (digitalRead(ESTOP_PIN) == LOW);
    debouncedEstopState = rawEstopState;
    lastEstopChangeMs = millis();
#else
    rawEstopState = false;
    debouncedEstopState = false;
    estopIsrTriggered = false;
    lastEstopChangeMs = millis();
#endif

    baseStepper.attach(
        "BASE",
        BASE_STEP_PIN, BASE_DIR_PIN, BASE_EN_PIN, BASE_LIMIT_PIN,
        BASE_INVERT_DIR,
        BASE_STEPS_PER_DEG, BASE_MIN_DEG, BASE_MAX_DEG,
        BASE_DEFAULT_SPEED_DEG_S, BASE_ACCEL_DEG_S2,
        BASE_HOME_DIR, BASE_HOME_POS_DEG, BASE_HOME_FAST_SPD, BASE_HOME_SLOW_SPD, BASE_HOME_BACKOFF_DEG
    );

    zStepper.attach(
        "Z-AXIS",
        Z_STEP_PIN, Z_DIR_PIN, Z_EN_PIN, Z_LIMIT_PIN,
        Z_INVERT_DIR,
        Z_STEPS_PER_MM, Z_MIN_MM, Z_MAX_MM,
        Z_DEFAULT_SPEED_MM_S, Z_ACCEL_MM_S2,
        Z_HOME_DIR, Z_HOME_POS_MM, Z_HOME_FAST_SPD, Z_HOME_SLOW_SPD, Z_HOME_BACKOFF_MM
    );

    baseStepper.setLimitActiveLow(BASE_LIMIT_ACTIVE_LOW);
    zStepper.setLimitActiveLow(Z_LIMIT_ACTIVE_LOW);

    elbowServo.attach(ELBOW_PIN, ELBOW_PWM_CHANNEL, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 90.0f, CALIB_ELBOW_INVERT, 0.0f);
    gripperServo.attach(GRIPPER_PIN, GRIPPER_PWM_CHANNEL, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 90.0f, CALIB_GRIPPER_INVERT, 0.0f);

    elbowServo.setSpeed(SERVO_DEFAULT_SPEED_DEG_S);
    gripperServo.setSpeed(SERVO_DEFAULT_SPEED_DEG_S);

    loadNetConfigFromNvs();
    loadConfigAndSequenceFromNvs();
    estopIsrTriggered = false;
    lastEstopIsrUs = micros();
#if ENABLE_HARDWARE_ESTOP
    attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), onHardwareEstopISR, FALLING);
#endif
    initWifiAndOta();
    initEspNow();
    connectMqttNow();
    printHelp();

    if (debouncedEstopState) {
        Serial.println(F("[ALERT] Booting with E-STOP pin LOW! Holding motors disabled."));
        emergencyStop(false);
    } else if (autoHomeOnBoot) {
        Serial.println(F("[BOOT] One-time power-up homing initiated (Z UP to top switch -> Base 0deg -> Dock)..."));
        startHomeAll(true);
    } else {
        Serial.println(F("[BOOT] Safe Bring-Up mode (AUTO_HOME=OFF). Verify switches with DIAG before HOME."));
        sendTelemetry();
    }
}

void loop() {
    processSerialInput();
    mqttClient.pollRx(onMqttCommand);
    updateHardwareEStop();

    if (!baseStepper.isMoving() && !zStepper.isMoving() && homeAllPhase == HOME_ALL_NONE) {
        serviceWirelessIdle();
    }

    bool wasPeerOnline = isPeerOnline();
    processEspNowMailbox();
    bool nowPeerOnline = isPeerOnline();
    if (!wasPeerOnline && nowPeerOnline) {
        Serial.printf("[SYNC] Peer Arm %d ONLINE!\n", armRoleWelder ? 1 : 2);
    } else if (wasPeerOnline && !nowPeerOnline) {
        Serial.println(F("[SYNC] Peer heartbeat timed out (WAITING PEER)..."));
    }

    bool wasBaseMov    = baseStepper.isMoving();
    bool wasBaseHoming = baseStepper.isHoming();
    bool wasBaseHomed  = baseStepper.isHomed();
    bool wasBaseLim    = baseStepper.getLimitState();
    bool wasBaseEn     = baseStepper.isEnabled();

    bool wasZMov       = zStepper.isMoving();
    bool wasZHoming    = zStepper.isHoming();
    bool wasZHomed     = zStepper.isHomed();
    bool wasZLim       = zStepper.getLimitState();
    bool wasZEn        = zStepper.isEnabled();

    bool wasElbowMov   = elbowServo.isMoving();
    bool wasGripperMov = gripperServo.isMoving();
    bool wasWeldActive = weldActive;
    bool wasDocking    = (dockPhase != DOCK_IDLE);
    bool wasEstopSw    = softwareEstopLatched;
    bool wasCanResume  = canResumeSequence;

    if (!debouncedEstopState && !softwareEstopLatched && !estopIsrTriggered) {
        baseStepper.update();
        zStepper.update();
        elbowServo.update();
        gripperServo.update();
    }
    updateWeldPulse();

    updateHomeAllCoordinator();
    updateDocking();
    updateSequencer();

    bool stateChanged =
        (wasPeerOnline != nowPeerOnline)             ||
        (wasBaseMov    != baseStepper.isMoving())    ||
        (wasBaseHoming != baseStepper.isHoming())    ||
        (wasBaseHomed  != baseStepper.isHomed())     ||
        (wasBaseLim    != baseStepper.getLimitState())||
        (wasBaseEn     != baseStepper.isEnabled())   ||
        (wasZMov       != zStepper.isMoving())       ||
        (wasZHoming    != zStepper.isHoming())       ||
        (wasZHomed     != zStepper.isHomed())        ||
        (wasZLim       != zStepper.getLimitState())   ||
        (wasZEn        != zStepper.isEnabled())      ||
        (wasElbowMov   != elbowServo.isMoving())     ||
        (wasGripperMov != gripperServo.isMoving())   ||
        (wasWeldActive != weldActive)                ||
        (wasDocking    != (dockPhase != DOCK_IDLE))  ||
        (wasEstopSw    != softwareEstopLatched)      ||
        (wasCanResume  != canResumeSequence);

    unsigned long now = millis();
    bool anyActive = baseStepper.isMoving() || zStepper.isMoving() ||
                     elbowServo.isMoving() || gripperServo.isMoving() ||
                     isSequenceRunning || (dockPhase != DOCK_IDLE);

    if (stateChanged || (anyActive && (now - lastTelemetryStreamTime >= TELEMETRY_STREAM_INTERVAL_MS))) {
        sendTelemetry(stateChanged);
        lastTelemetryStreamTime = now;
    }
}
