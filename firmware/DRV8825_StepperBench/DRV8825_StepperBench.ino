/*
 * ============================================================================
 * DRV8825 + NEMA 17 Stepper Motor Diagnostic & Bench Test (ESP32)
 * ============================================================================
 * Matches your live ESP32 <-> DRV8825 wiring:
 *   EN_PIN   -> GPIO 14  (Active LOW: LOW = driver ON / holding torque, HIGH = freewheel)
 *   STEP_PIN -> GPIO 33
 *   DIR_PIN  -> GPIO 32
 *
 * Critical Hardware Checklist for DRV8825 Torque & Smooth Motion:
 *   1. RESET & SLEEP: Tie BOTH pins together to ESP32 3.3V (never leave floating).
 *   2. VMOT Power:    12V - 24V DC (>= 2A recommended) with a 100uF electrolytic
 *                     capacitor directly across VMOT and GND near the DRV8825.
 *   3. Common GND:    ESP32 GND MUST be connected to DRV8825 logic GND & PSU GND.
 *   4. Microstepping: Wire M2 -> 3.3V (M0=L, M1=L, M2=H) for 1/16 microstepping
 *                     (3200 steps/rev, matches AppCalibTest.ino!). This sketch
 *                     defaults to 1/16 microstepping out of the box.
 *   5. Current Vref:  Measure voltage from the pot metal screw to GND while logic
 *                     is powered. On standard R100 (0.1 ohm) boards:
 *                       I_max = 2 * Vref  (e.g., Vref = 0.55V -> 1.1A limit).
 *                     Always verify your board's sense resistor (R100 vs R050).
 *   6. Coil Pairs:    One coil goes to A1/A2, the second coil goes to B1/B2.
 *                     Never swap wires between A and B.
 *
 * Open Arduino Serial Monitor at 115200 baud (Newline / Both NL & CR).
 * ============================================================================
 */

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

// Exact ESP32 -> DRV8825 Pinout
const int EN_PIN   = 27;
const int STEP_PIN = 25;
const int DIR_PIN  = 26;

// DRV8825 Datasheet Timing Margins (min 1.9 us pulse, 650 ns dir setup)
const uint32_t STEP_PULSE_US = 5;
const uint32_t DIR_SETUP_US  = 5;

// Stepper / Driver Geometry
const int BASE_FULL_STEPS_PER_REV = 200; // 1.8 deg/step NEMA 17
int microstepFactor               = 16;  // 1/16 microstepping (wire DRV8825 M2 -> 3.3V, M0/M1 open/GND)

// Motion Configuration
float targetRpm         = 60.0f;   // Default target speed (safe, high-torque range)
float accelStepsPerSec2 = 6400.0f; // Trapezoidal accel/decel ramp (steps/s^2 @ 1/16)
float minStartStepsSec  = 25.0f;   // Minimum start/stop full-step equiv speed (steps/s)

// Bench Modes
enum BenchMode : uint8_t {
  MODE_IDLE = 0,
  MODE_HOLD_TORQUE,
  MODE_CRAWL_CHECK,
  MODE_RAMP_LOOP,
  MODE_RESONANCE_SWEEP,
  MODE_RELATIVE_MOVE,
  MODE_TIMED_RUN
};

BenchMode activeMode     = MODE_IDLE;
bool      driverEnabled  = false;
bool      currentDirCw   = true;

// Trapezoidal Move State
long      moveStepsRemaining = 0;
float     moveTargetSpeed    = 200.0f;
float     currentSpeed       = 0.0f;   // steps/s
uint32_t  nextStepUs         = 0;
uint32_t  lastTelemetryMs    = 0;

//Crawl / Loop / Sweep Substates
uint8_t   subPhase           = 0;
uint32_t  phaseStartMs       = 0;
uint32_t  sweepStartUs       = 0;
float     sweepStartSpeed    = 20.0f;
float     sweepEndSpeed      = 1200.0f;
const uint32_t SWEEP_DURATION_US = 8000000UL; // 8-second sweep

// Timed One-Direction Run State
uint32_t  timedRunStartMs    = 0;
uint32_t  timedRunDurationMs = 0;     // 0 = continuous until STOP
bool      timedRunStopping   = false;
long      timedRunStepCount  = 0;
bool      autoDisableOnIdle  = false; // When true, sets EN=HIGH after moves to stay cool & silent

String serialBuffer = "";

// ----------------------------------------------------------------------------
// Low-Level DRV8825 Helpers
// ----------------------------------------------------------------------------
float getStepsPerRev() {
  return (float)(BASE_FULL_STEPS_PER_REV * microstepFactor);
}

float rpmToStepsPerSec(float rpm) {
  return (rpm * getStepsPerRev()) / 60.0f;
}

float stepsPerSecToRpm(float sps) {
  float spr = getStepsPerRev();
  return (spr > 0.0f) ? (sps * 60.0f / spr) : 0.0f;
}

void setDriverEnabled(bool enable) {
  driverEnabled = enable;
  digitalWrite(EN_PIN, enable ? LOW : HIGH); // DRV8825 EN is active LOW
}

void setDirection(bool cw) {
  if (cw != currentDirCw) {
    currentDirCw = cw;
    digitalWrite(DIR_PIN, cw ? HIGH : LOW);
    delayMicroseconds(DIR_SETUP_US);
  }
}

inline void pulseStep() {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
}

uint32_t speedToIntervalUs(float sps) {
  if (sps < 1.0f) sps = 1.0f;
  uint32_t us = (uint32_t)(1000000.0f / sps);
  // Keep above minimum pulse + small margin
  if (us < (STEP_PULSE_US + 40UL)) us = STEP_PULSE_US + 40UL;
  return us;
}

void startTrapezoidalMove(long signedSteps, float rpmLimit) {
  if (signedSteps == 0) {
    moveStepsRemaining = 0;
    return;
  }
  setDriverEnabled(true);
  setDirection(signedSteps > 0);
  moveStepsRemaining = labs(signedSteps);

  float minSps = minStartStepsSec * (float)microstepFactor;
  if (minSps < 10.0f) minSps = 10.0f;
  float reqSps = rpmToStepsPerSec(fabsf(rpmLimit));
  if (reqSps < minSps) reqSps = minSps;

  moveTargetSpeed = reqSps;
  currentSpeed    = minSps;
  nextStepUs      = micros() + speedToIntervalUs(currentSpeed);
  lastTelemetryMs = millis();
}

// ----------------------------------------------------------------------------
// UI & Command Reference
// ----------------------------------------------------------------------------
void printSettings() {
  Serial.printf("[CFG] EN=%s | AutoDis=%s | Microstep=1/%d (%ld steps/rev) | Target=%.1f RPM (%.1f steps/s) | Accel=%.0f steps/s^2\n",
                driverEnabled ? "ON (LOCKED)" : "OFF (FREE)",
                autoDisableOnIdle ? "ON" : "OFF",
                microstepFactor,
                (long)getStepsPerRev(),
                targetRpm,
                rpmToStepsPerSec(targetRpm),
                accelStepsPerSec2);
}

void printHelp() {
  Serial.println(F("\n================ DRV8825 BENCH DIAGNOSTIC MENU ================"));
  Serial.printf("Pins: EN=%d (active LOW), STEP=%d, DIR=%d\n", EN_PIN, STEP_PIN, DIR_PIN);
  printSettings();
  Serial.println(F("---------------------------------------------------------------"));
  Serial.println(F("  CW <sec>    -> Run CLOCKWISE for <sec> seconds (e.g. CW 3 or CW 2.5; CW = continuous)"));
  Serial.println(F("  CCW <sec>   -> Run COUNTER-CLOCKWISE for <sec> seconds (e.g. CCW 5; CCW = continuous)"));
  Serial.println(F("  AUTODIS ON/OFF -> Auto-disable driver after moves (stops heat & idle hiss)"));
  Serial.println(F("  T           -> Holding Torque Test (locks rotor; test by hand)"));
  Serial.println(F("  S           -> Slow Crawl Check (20 steps CW then 20 CCW @ 5 sps)"));
  Serial.println(F("  R           -> Smooth Ramped Back-and-Forth Loop (recommended)"));
  Serial.println(F("  W           -> Resonance Speed Sweep (finds smooth RPM bands)"));
  Serial.println(F("  M <steps>   -> Move exact steps w/ ramp (e.g. M 200 or M -3200)"));
  Serial.println(F("  RPM <val>   -> Set target speed in RPM (e.g. RPM 60)"));
  Serial.println(F("  MICRO <n>   -> Set microstep 1,2,4,8,16,32 (e.g. MICRO 16)"));
  Serial.println(F("  ACCEL <val> -> Set acceleration in steps/s^2 (e.g. ACCEL 1600)"));
  Serial.println(F("  EN / DIS    -> Enable (lock) or Disable (freewheel) DRV8825"));
  Serial.println(F("  STOP        -> Stop motion immediately"));
  Serial.println(F("  H           -> Show this help menu"));
  Serial.println(F("===============================================================\n"));
}

// ----------------------------------------------------------------------------
// Command Starters
// ----------------------------------------------------------------------------
void enterIdle(bool keepEnabled = true) {
  activeMode = MODE_IDLE;
  moveStepsRemaining = 0;
  currentSpeed = 0.0f;
  setDriverEnabled(keepEnabled);
}

void startHoldTorqueTest() {
  enterIdle(true);
  activeMode = MODE_HOLD_TORQUE;
  Serial.println(F("\n[TEST: T] HOLDING TORQUE CHECK ACTIVE (step pulses stopped, EN=LOW)."));
  Serial.println(F(" -> Gently try twisting the motor gear/shaft by hand:"));
  Serial.println(F("    - Strong resistance: Vref + PSU + RESET/SLEEP are healthy."));
  Serial.println(F("    - Weak or spins freely: Check RESET/SLEEP=3.3V, PSU >=12V, or raise Vref."));
  Serial.println(F("    - Send STOP or another command when finished.\n"));
}

void startCrawlCheck() {
  enterIdle(true);
  activeMode = MODE_CRAWL_CHECK;
  subPhase = 0; // 0 = 36 deg CW, 1 = 36 deg CCW
  long crawlSteps = 20L * (long)microstepFactor;
  float crawlSps  = 5.0f * (float)microstepFactor;
  moveStepsRemaining = crawlSteps;
  setDirection(true);
  currentSpeed = crawlSps;
  nextStepUs = micros() + speedToIntervalUs(currentSpeed);
  Serial.printf("\n[TEST: S] SLOW CRAWL / COIL PAIRING CHECK (%.0f steps/s @ 1/%d).\n",
                crawlSps, microstepFactor);
  Serial.printf(" -> Watch shaft/gear: it should tick smoothly %ld steps (36 deg) CW, then CCW.\n", crawlSteps);
  Serial.println(F(" -> If it twitches back-and-forth on place, your A1/A2/B1/B2 coils are mispaired.\n"));
}

void startRampLoop() {
  enterIdle(true);
  activeMode = MODE_RAMP_LOOP;
  subPhase = 0; // 0=CW run, 1=pause, 2=CCW run, 3=pause
  long revSteps = (long)lroundf(getStepsPerRev());
  if (revSteps < 50) revSteps = 50;
  Serial.printf("\n[TEST: R] SMOOTH RAMPED LOOP (+/- %ld steps @ %.1f RPM, Accel %.0f steps/s^2).\n",
                revSteps, targetRpm, accelStepsPerSec2);
  Serial.println(F(" -> Send STOP to halt.\n"));
  startTrapezoidalMove(revSteps, targetRpm);
}

void startResonanceSweep() {
  enterIdle(true);
  activeMode = MODE_RESONANCE_SWEEP;
  setDirection(true);
  sweepStartSpeed = 20.0f * (float)microstepFactor;
  sweepEndSpeed   = 1200.0f * (float)microstepFactor;
  if (sweepEndSpeed > 6400.0f) sweepEndSpeed = 6400.0f;
  currentSpeed    = sweepStartSpeed;
  sweepStartUs    = micros();
  nextStepUs      = sweepStartUs + speedToIntervalUs(currentSpeed);
  lastTelemetryMs = millis();
  Serial.printf("\n[TEST: W] RESONANCE SWEEP (%.0f -> %.0f steps/s over 8s, 1/%d microstep).\n",
                sweepStartSpeed, sweepEndSpeed, microstepFactor);
  Serial.println(F(" -> Listen & watch where vibration disappears; note the smooth RPM!\n"));
}

void startRelativeMove(long steps) {
  if (steps == 0) {
    Serial.println(F("[MOVE] Ignored 0-step move."));
    return;
  }
  enterIdle(true);
  activeMode = MODE_RELATIVE_MOVE;
  Serial.printf("[MOVE] %ld steps %s @ %.1f RPM (Accel %.0f steps/s^2)...\n",
                steps, (steps > 0) ? "CW" : "CCW", targetRpm, accelStepsPerSec2);
  startTrapezoidalMove(steps, targetRpm);
}

void startTimedRun(bool cw, float seconds) {
  enterIdle(true);
  activeMode = MODE_TIMED_RUN;
  setDirection(cw);

  float minSps = minStartStepsSec * (float)microstepFactor;
  if (minSps < 10.0f) minSps = 10.0f;
  float reqSps = rpmToStepsPerSec(fabsf(targetRpm));
  if (reqSps < minSps) reqSps = minSps;

  moveTargetSpeed    = reqSps;
  currentSpeed       = minSps;
  timedRunStartMs    = millis();
  timedRunDurationMs = (seconds > 0.0f) ? (uint32_t)lroundf(seconds * 1000.0f) : 0UL;
  timedRunStopping   = false;
  timedRunStepCount  = 0;
  nextStepUs         = micros() + speedToIntervalUs(currentSpeed);
  lastTelemetryMs    = millis();

  if (timedRunDurationMs > 0) {
    Serial.printf("[RUN] %s for %.2f s @ %.1f RPM (1/%d microstep, Accel %.0f steps/s^2)...\n",
                  cw ? "CLOCKWISE" : "COUNTER-CLOCKWISE",
                  (float)timedRunDurationMs / 1000.0f,
                  targetRpm,
                  microstepFactor,
                  accelStepsPerSec2);
  } else {
    Serial.printf("[RUN] %s CONTINUOUS @ %.1f RPM (1/%d microstep) -> Send STOP to halt.\n",
                  cw ? "CLOCKWISE" : "COUNTER-CLOCKWISE",
                  targetRpm,
                  microstepFactor);
  }
}

// ----------------------------------------------------------------------------
// Serial Command Parser
// ----------------------------------------------------------------------------
void handleSerialCommand(String raw) {
  raw.trim();
  if (raw.length() == 0) return;

  String upper = raw;
  upper.toUpperCase();

  if (upper == "H" || upper == "HELP" || upper == "?") {
    printHelp();
  } else if (upper == "T") {
    startHoldTorqueTest();
  } else if (upper == "S") {
    startCrawlCheck();
  } else if (upper == "R") {
    startRampLoop();
  } else if (upper == "W") {
    startResonanceSweep();
  } else if (upper == "CW") {
    startTimedRun(true, 0.0f);
  } else if (upper.startsWith("CW ")) {
    float sec = (float)atof(raw.substring(3).c_str());
    if (sec >= 0.0f && sec <= 3600.0f) {
      startTimedRun(true, sec);
    } else {
      Serial.println(F("[ERR] Duration must be 0..3600 seconds."));
    }
  } else if (upper == "CCW") {
    startTimedRun(false, 0.0f);
  } else if (upper.startsWith("CCW ")) {
    float sec = (float)atof(raw.substring(4).c_str());
    if (sec >= 0.0f && sec <= 3600.0f) {
      startTimedRun(false, sec);
    } else {
      Serial.println(F("[ERR] Duration must be 0..3600 seconds."));
    }
  } else if (upper == "AUTODIS ON") {
    autoDisableOnIdle = true;
    if (activeMode == MODE_IDLE || activeMode == MODE_HOLD_TORQUE) {
      enterIdle(false);
    }
    Serial.println(F("[CFG] Auto-disable ON: driver will turn OFF after moves (cool & silent)."));
  } else if (upper == "AUTODIS OFF") {
    autoDisableOnIdle = false;
    Serial.println(F("[CFG] Auto-disable OFF: driver stays ENABLED (holding torque) after moves."));
  } else if (upper == "STOP") {
    enterIdle(!autoDisableOnIdle);
    Serial.println(autoDisableOnIdle
                     ? F("[STOP] Motion halted (driver auto-disabled / cool-down).")
                     : F("[STOP] Motion halted (driver still ENABLED / holding)."));
  } else if (upper == "EN") {
    setDriverEnabled(true);
    Serial.println(F("[EN] Driver ENABLED (EN_PIN = LOW, holding torque ON)."));
  } else if (upper == "DIS") {
    enterIdle(false);
    Serial.println(F("[DIS] Driver DISABLED (EN_PIN = HIGH, shaft spins freely)."));
  } else if (upper.startsWith("M ")) {
    long steps = atol(raw.substring(2).c_str());
    startRelativeMove(steps);
  } else if (upper.startsWith("RPM ")) {
    float val = (float)atof(raw.substring(4).c_str());
    if (val >= 1.0f && val <= 600.0f) {
      targetRpm = val;
      Serial.printf("[CFG] Target speed set to %.1f RPM (%.1f steps/s @ 1/%d).\n",
                    targetRpm, rpmToStepsPerSec(targetRpm), microstepFactor);
    } else {
      Serial.println(F("[ERR] RPM must be between 1 and 600."));
    }
  } else if (upper.startsWith("MICRO ")) {
    int m = atoi(raw.substring(6).c_str());
    if (m == 1 || m == 2 || m == 4 || m == 8 || m == 16 || m == 32) {
      float ratio = (float)m / (float)microstepFactor;
      microstepFactor = m;
      accelStepsPerSec2 = accelStepsPerSec2 * ratio;
      if (accelStepsPerSec2 < 100.0f) accelStepsPerSec2 = 100.0f;
      if (accelStepsPerSec2 > 20000.0f) accelStepsPerSec2 = 20000.0f;
      Serial.printf("[CFG] Microstep = 1/%d (%ld steps/rev). Match M0/M1/M2 jumpers! Auto-scaled Accel = %.0f steps/s^2.\n",
                    microstepFactor, (long)getStepsPerRev(), accelStepsPerSec2);
    } else {
      Serial.println(F("[ERR] Valid MICRO values: 1, 2, 4, 8, 16, 32."));
    }
  } else if (upper.startsWith("ACCEL ")) {
    float a = (float)atof(raw.substring(6).c_str());
    if (a >= 20.0f && a <= 50000.0f) {
      accelStepsPerSec2 = a;
      Serial.printf("[CFG] Acceleration set to %.0f steps/s^2.\n", accelStepsPerSec2);
    } else {
      Serial.println(F("[ERR] ACCEL must be between 20 and 50000 steps/s^2."));
    }
  } else {
    Serial.printf("[ERR] Unknown command '%s'. Type H for help.\n", raw.c_str());
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialBuffer.length() > 0) {
        handleSerialCommand(serialBuffer);
        serialBuffer = "";
      }
    } else if (serialBuffer.length() < 64) {
      serialBuffer += c;
    }
  }
}

// ----------------------------------------------------------------------------
// Non-Blocking Trapezoidal Motion Stepper Tick
// ----------------------------------------------------------------------------
// Returns true while steps remain, false once the move completes.
bool serviceTrapezoidalStep() {
  if (moveStepsRemaining <= 0) return false;

  uint32_t now = micros();
  if ((int32_t)(now - nextStepUs) < 0) {
    return true;
  }

  pulseStep();
  moveStepsRemaining--;

  if (moveStepsRemaining <= 0) {
    currentSpeed = 0.0f;
    return false;
  }

  float minSps = minStartStepsSec * (float)microstepFactor;
  if (minSps < 10.0f) minSps = 10.0f;
  float vMax = (moveTargetSpeed > minSps) ? moveTargetSpeed : minSps;
  float dtSec = (currentSpeed > 1.0f) ? (1.0f / currentSpeed) : 0.01f;

  // Steps required to decelerate smoothly from currentSpeed down to minSps
  float dvSq = (currentSpeed * currentSpeed) - (minSps * minSps);
  float stopDist = (dvSq > 0.0f && accelStepsPerSec2 > 0.0f)
                     ? (dvSq / (2.0f * accelStepsPerSec2))
                     : 0.0f;

  if ((float)moveStepsRemaining <= stopDist) {
    currentSpeed -= accelStepsPerSec2 * dtSec;
    if (currentSpeed < minSps) currentSpeed = minSps;
  } else if (currentSpeed < vMax) {
    currentSpeed += accelStepsPerSec2 * dtSec;
    if (currentSpeed > vMax) currentSpeed = vMax;
  }

  uint32_t intervalUs = speedToIntervalUs(currentSpeed);
  nextStepUs += intervalUs;
  if ((int32_t)(micros() - nextStepUs) >= 0) {
    nextStepUs = micros() + intervalUs;
  }
  return true;
}

// ----------------------------------------------------------------------------
// Setup & Loop
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(EN_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  setDriverEnabled(true);

  printHelp();
  // Start ready in Holding Torque mode so user can immediately check Vref/holding torque
  startHoldTorqueTest();
}

void loop() {
  pollSerial();

  switch (activeMode) {
    case MODE_IDLE:
    case MODE_HOLD_TORQUE:
      break;

    case MODE_CRAWL_CHECK: {
      uint32_t now = micros();
      if ((int32_t)(now - nextStepUs) >= 0) {
        pulseStep();
        moveStepsRemaining--;
        nextStepUs = now + speedToIntervalUs(5.0f * (float)microstepFactor);

        if (moveStepsRemaining <= 0) {
          if (subPhase == 0) {
            subPhase = 1;
            long crawlSteps = 20L * (long)microstepFactor;
            moveStepsRemaining = crawlSteps;
            setDirection(false);
            Serial.printf("[TEST: S] Reversing: %ld steps (36 deg) CCW...\n", crawlSteps);
          } else {
            Serial.println(F("[TEST: S] Crawl check complete!"));
            enterIdle(!autoDisableOnIdle);
          }
        }
      }
      break;
    }

    case MODE_RELATIVE_MOVE: {
      if (!serviceTrapezoidalStep()) {
        Serial.println(F("[MOVE] Done."));
        enterIdle(!autoDisableOnIdle);
      }
      break;
    }

    case MODE_RAMP_LOOP: {
      if (subPhase == 0 || subPhase == 2) {
        if (!serviceTrapezoidalStep()) {
          subPhase++; // 1 or 3 (pause)
          phaseStartMs = millis();
        }
      } else if (millis() - phaseStartMs >= 400UL) {
        long revSteps = (long)lroundf(getStepsPerRev());
        if (revSteps < 50) revSteps = 50;
        if (subPhase == 1) {
          subPhase = 2;
          startTrapezoidalMove(-revSteps, targetRpm);
          Serial.println(F("[TEST: R] Reversing CCW..."));
        } else {
          subPhase = 0;
          startTrapezoidalMove(revSteps, targetRpm);
          Serial.println(F("[TEST: R] Running CW..."));
        }
      }
      break;
    }

    case MODE_RESONANCE_SWEEP: {
      uint32_t nowUs = micros();
      uint32_t elapsedUs = nowUs - sweepStartUs;
      if (elapsedUs >= SWEEP_DURATION_US) {
        Serial.println(F("[TEST: W] Resonance sweep finished!"));
        enterIdle(!autoDisableOnIdle);
        break;
      }

      float progress = (float)elapsedUs / (float)SWEEP_DURATION_US;
      currentSpeed = sweepStartSpeed + (sweepEndSpeed - sweepStartSpeed) * progress;

      if ((int32_t)(nowUs - nextStepUs) >= 0) {
        pulseStep();
        nextStepUs = nowUs + speedToIntervalUs(currentSpeed);
      }

      if (millis() - lastTelemetryMs >= 500UL) {
        lastTelemetryMs = millis();
        Serial.printf("  Sweep: %6.1f steps/s | %5.1f RPM (step interval ~%lu us)\n",
                      currentSpeed,
                      stepsPerSecToRpm(currentSpeed),
                      (unsigned long)speedToIntervalUs(currentSpeed));
      }
      break;
    }

    case MODE_TIMED_RUN: {
      uint32_t nowMs = millis();
      if (timedRunDurationMs > 0 && !timedRunStopping && (nowMs - timedRunStartMs >= timedRunDurationMs)) {
        timedRunStopping = true;
      }

      uint32_t nowUs = micros();
      if ((int32_t)(nowUs - nextStepUs) >= 0) {
        pulseStep();
        timedRunStepCount++;

        float minSps = minStartStepsSec * (float)microstepFactor;
        if (minSps < 10.0f) minSps = 10.0f;
        float vMax  = (moveTargetSpeed > minSps) ? moveTargetSpeed : minSps;
        float dtSec = (currentSpeed > 1.0f) ? (1.0f / currentSpeed) : 0.01f;

        if (timedRunStopping) {
          currentSpeed -= accelStepsPerSec2 * dtSec;
          if (currentSpeed <= minSps) {
            float elapsedSec = (float)(millis() - timedRunStartMs) / 1000.0f;
            Serial.printf("[RUN] Finished %s | Steps: %ld | Elapsed: %.2f s\n",
                          currentDirCw ? "CLOCKWISE" : "COUNTER-CLOCKWISE",
                          timedRunStepCount,
                          elapsedSec);
            enterIdle(!autoDisableOnIdle);
            if (autoDisableOnIdle) {
              Serial.println(F("[COOL] Driver disabled (EN=HIGH) -> cool & silent."));
            }
            break;
          }
        } else if (currentSpeed < vMax) {
          currentSpeed += accelStepsPerSec2 * dtSec;
          if (currentSpeed > vMax) currentSpeed = vMax;
        }

        uint32_t intervalUs = speedToIntervalUs(currentSpeed);
        nextStepUs += intervalUs;
        if ((int32_t)(micros() - nextStepUs) >= 0) {
          nextStepUs = micros() + intervalUs;
        }
      }

      if (nowMs - lastTelemetryMs >= 1000UL) {
        lastTelemetryMs = nowMs;
        float elapsedSec = (float)(nowMs - timedRunStartMs) / 1000.0f;
        if (timedRunDurationMs > 0) {
          Serial.printf("  [RUN] %.1f / %.1f s | %.1f RPM | Steps: %ld\n",
                        elapsedSec,
                        (float)timedRunDurationMs / 1000.0f,
                        stepsPerSecToRpm(currentSpeed),
                        timedRunStepCount);
        } else {
          Serial.printf("  [RUN] %.1f s (cont) | %.1f RPM | Steps: %ld\n",
                        elapsedSec,
                        stepsPerSecToRpm(currentSpeed),
                        timedRunStepCount);
        }
      }
      break;
    }
  }
}
