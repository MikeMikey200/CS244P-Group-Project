#include <Arduino.h>
#include <esp_task_wdt.h>
#include <math.h>
#include "safety.h"
#include "config.h"
#include "types.h"
#include "shared.h"
#include "mpu6050.h"
#include "oled.h"

constexpr int BUZZER_CHANNEL = 4;   // LEDC channel for the buzzer tone

// Trip state
static State    safetyState = State::TRIPPED;   // fail safe: always start tripped
static Cause    tripCause   = Cause::BOOT;
static float    tripValue = NAN, tripLimit = NAN;
static uint32_t tripAtMs = 0;
static bool     ackReady = false;               // conditions normal long enough for ACK to reset

// Tilt filter and the latest readings
static Vec3  gyroBias{0, 0, 0};
static Vec3  upVector{0, 0, 1};     // filtered "up" direction in the sensor's frame
static Vec3  uprightRef{0, 0, 1};   // what "upright" looks like; set by CAL, saved in flash
static bool  filterReady = false;
static Vec3  accelG{0, 0, 0};
static float tiltDeg = 0, dynamicG = 0, vibRms = 0, peakDynamicG = 0;

// Sensor health
static bool     sensorOk = false;
static uint16_t failedReads = 0, identicalSamples = 0, goodSamplesInRow = 0;
static uint8_t  previousRaw[MPU_SAMPLE_BYTES] = {0};
static uint32_t lastSensorResetMs = 0;

// Detection
static bool     tiltOverLimit = false;
static uint32_t tiltOverSinceMs = 0;
static uint16_t vibOverWindows = 0, impactSamplesOver = 0;
static float    impactPeak = 0;
static uint32_t normalSinceMs = 0;
static const char* notReadyReason = "SETTLING";
static uint32_t lastNearLimitMs = 0, lastWarnEventMs = 0;
static bool     warnEverSent = false;

// Running sums for the current 1 s vibration window (per axis: sum and sum of squares)
static double   vibSumX = 0, vibSumY = 0, vibSumZ = 0, vibSumSqX = 0, vibSumSqY = 0, vibSumSqZ = 0;
static uint16_t vibSampleCount = 0;

// Buttons: disagreeCount = samples in a row the pin has disagreed with isDown (debouncing)
struct Button { uint8_t pin; uint8_t disagreeCount; bool isDown; };
static Button ackButton{BTN_ACK, 0, false}, estopButton{BTN_ESTOP, 0, false};
static uint16_t currentBuzzerHz = 0;

// Debounced: true once, on the press.
static bool buttonPressed(Button& button) {
  const bool pinLow = digitalRead(button.pin) == LOW;  // INPUT_PULLUP, button to GND
  if (pinLow == button.isDown) { button.disagreeCount = 0; return false; }
  if (++button.disagreeCount < DEBOUNCE_SAMPLES) return false;
  button.disagreeCount = 0;
  button.isDown = pinLow;
  return pinLow;
}

// Lock out and send TRIP, every controller's order to shut down. The first cause wins until ACK.
static void trip(Cause cause, float value, float limit, uint32_t now) {
  if (safetyState == State::TRIPPED) return;
  safetyState = State::TRIPPED;
  tripCause = cause;
  tripValue = value;
  tripLimit = limit;
  tripAtMs = now;
  pushEvent(EvType::TRIP, cause, value, limit);
}

// Read the MPU-6050 and update tilt, impact and vibration. Returns true when a 1 s window finished.
static bool sensorStep(float dt, uint32_t now) {
  uint8_t sample[MPU_SAMPLE_BYTES];
  const bool readOk = mpuReadSample(sample);
  bool isNewSample = false;
  if (readOk) {
    failedReads = 0;
    if (memcmp(sample, previousRaw, sizeof sample) == 0) {
      if (identicalSamples < 0xFFFF) identicalSamples++;
    } else {
      identicalSamples = 0;
      isNewSample = true;
    }
    memcpy(previousRaw, sample, sizeof sample);
  } else if (failedReads < 0xFFFF) {
    failedReads++;
  }

  // Missing or frozen data is a fault, and a fault trips. Try to wake the chip once a second.
  if (failedReads >= SENSOR_MAX_FAILS || identicalSamples >= SENSOR_FROZEN_SAMPLES) {
    goodSamplesInRow = 0;
    if (sensorOk) {
      sensorOk = false;
      trip(Cause::SENSOR, NAN, NAN, now);
    }
    if (now - lastSensorResetMs >= 1000) {
      lastSensorResetMs = now;
      mpuConfigure();
      filterReady = false;
    }
  } else if (isNewSample && !sensorOk && ++goodSamplesInRow >= SENSOR_RECOVER_SAMPLES) {
    sensorOk = true;
  } else if (!readOk) {
    goodSamplesInRow = 0;
  }
  if (!isNewSample) return false;

  // Tilt: complementary filter on the "up" vector
  Vec3 gyroDps;
  decodeRaw(sample, accelG, gyroDps);
  gyroDps = vsub(gyroDps, gyroBias);
  const float accelMagnitude = vnorm(accelG);
  if (!filterReady) {
    if (accelMagnitude < 0.5f) return false;
    upVector = vscale(accelG, 1.0f / accelMagnitude);
    filterReady = true;
  }
  // 1) Rotate "up" by what the gyro measured this step
  const Vec3 rotation = vscale(gyroDps, DEG_TO_RAD * dt);
  Vec3 predicted = vadd(upVector, vcross(upVector, rotation));
  // 2) Pull it toward the accelerometer, but only when that reads about 1 g (not during a jolt)
  if (accelMagnitude > ACCEL_TRUST_MIN_G && accelMagnitude < ACCEL_TRUST_MAX_G) {
    predicted = vadd(vscale(predicted, FILTER_ALPHA), vscale(accelG, (1.0f - FILTER_ALPHA) / accelMagnitude));
  }
  upVector = vunit(predicted);
  tiltDeg = acosf(constrain(vdot(upVector, uprightRef), -1.0f, 1.0f)) * RAD_TO_DEG;

  // Impact: acceleration with gravity removed
  dynamicG = vnorm(vsub(accelG, upVector));
  peakDynamicG = max(peakDynamicG, dynamicG);

  // Vibration: RMS of acceleration about its mean, per 1 s window
  vibSumX += accelG.x; vibSumY += accelG.y; vibSumZ += accelG.z;
  vibSumSqX += (double)accelG.x * accelG.x; vibSumSqY += (double)accelG.y * accelG.y; vibSumSqZ += (double)accelG.z * accelG.z;
  if (++vibSampleCount < VIB_WINDOW_SAMPLES) return false;
  const double sampleCount = vibSampleCount;
  const double variance = (vibSumSqX / sampleCount - (vibSumX / sampleCount) * (vibSumX / sampleCount))
                        + (vibSumSqY / sampleCount - (vibSumY / sampleCount) * (vibSumY / sampleCount))
                        + (vibSumSqZ / sampleCount - (vibSumZ / sampleCount) * (vibSumZ / sampleCount));
  vibRms = variance > 0 ? (float)sqrt(variance) : 0.0f;
  vibSumX = vibSumY = vibSumZ = vibSumSqX = vibSumSqY = vibSumSqZ = 0;
  vibSampleCount = 0;
  return true;
}

// Trip, warn, and decide whether conditions have been normal long enough for ACK.
static void detectStep(uint32_t now, bool windowDone) {
  const bool readingsValid = sensorOk && filterReady;
  if (readingsValid) {
    if (tiltDeg > TILT_LIMIT_DEG) {
      if (!tiltOverLimit) { tiltOverLimit = true; tiltOverSinceMs = now; }
      if (now - tiltOverSinceMs >= TILT_HOLD_MS) trip(Cause::TILT, tiltDeg, TILT_LIMIT_DEG, now);
    } else {
      tiltOverLimit = false;
    }

    if (windowDone) {
      vibOverWindows = vibRms > VIB_LIMIT_G ? vibOverWindows + 1 : 0;
      if (vibOverWindows >= VIB_WINDOWS) trip(Cause::VIBRATION, vibRms, VIB_LIMIT_G, now);
    }

    if (dynamicG > IMPACT_LIMIT_G) {
      impactSamplesOver++;
      impactPeak = max(impactPeak, dynamicG);
      if (impactSamplesOver >= IMPACT_SAMPLES) trip(Cause::IMPACT, impactPeak, IMPACT_LIMIT_G, now);
    } else {
      impactSamplesOver = 0;
      impactPeak = 0;
    }

    // Early warning: any reading above WARN_FRACTION of its limit
    Cause nearCause = Cause::NONE;
    float nearValue = NAN, nearLimit = NAN;
    if      (tiltDeg  > WARN_FRACTION * TILT_LIMIT_DEG) { nearCause = Cause::TILT;      nearValue = tiltDeg;  nearLimit = TILT_LIMIT_DEG; }
    else if (vibRms   > WARN_FRACTION * VIB_LIMIT_G)    { nearCause = Cause::VIBRATION; nearValue = vibRms;   nearLimit = VIB_LIMIT_G; }
    else if (dynamicG > WARN_FRACTION * IMPACT_LIMIT_G) { nearCause = Cause::IMPACT;    nearValue = dynamicG; nearLimit = IMPACT_LIMIT_G; }
    if (nearCause != Cause::NONE) {
      lastNearLimitMs = now;
      if (safetyState == State::NORMAL) {
        safetyState = State::WARNING;
        if (!warnEverSent || now - lastWarnEventMs >= WARN_EVENT_GAP_MS) {
          pushEvent(EvType::WARNING, Cause::NONE, nearValue, nearLimit, causeName(nearCause));
          lastWarnEventMs = now;
          warnEverSent = true;
        }
      }
    }
  }
  if (safetyState == State::WARNING && now - lastNearLimitMs >= WARN_HOLD_MS) safetyState = State::NORMAL;

  const char* reason = nullptr;
  if      (!readingsValid)                              reason = "SENSOR";
  else if (tiltDeg > TILT_LIMIT_DEG * ACK_TILT_FRACTION) reason = "TILT";
  else if (vibRms > VIB_LIMIT_G)                         reason = "VIBRATION";
  else if (dynamicG > IMPACT_LIMIT_G)                    reason = "IMPACT";
  if (reason) { normalSinceMs = now; notReadyReason = reason; }
  else if (now - normalSinceMs < ACK_STABLE_MS) notReadyReason = "SETTLING";
  ackReady = readingsValid && now - normalSinceMs >= ACK_STABLE_MS;
}

// ACK resets a trip only when it's safe. E-stop trips at once. CAL takes the current orientation as upright.
static void buttonStep(uint32_t now) {
  if (buttonPressed(ackButton) && safetyState == State::TRIPPED && ackReady) {
    pushEvent(EvType::ACK, tripCause, NAN, NAN, "button", now - tripAtMs);
    safetyState = State::NORMAL;
    tripCause = Cause::NONE;
    tripValue = tripLimit = NAN;
    tiltOverLimit = false; vibOverWindows = 0; impactSamplesOver = 0; impactPeak = 0;
  }
  if (buttonPressed(estopButton)) trip(Cause::MANUAL, NAN, NAN, now);

  if (calibrateRequested.exchange(false) && sensorOk && filterReady) {
    uprightRef = upVector;
    tiltDeg = 0;
    shareNewUpright(uprightRef);   // loop() saves it to flash
    pushEvent(EvType::CALIBRATED);
  }
}

// One LED at a time: red (flashing, or steady once ACK works), yellow (warning, or slow blink
// without the broker), green. The buzzer sounds while tripped by a hazard, not after a reboot.
static void outputStep(uint32_t now) {
  const bool isTripped = safetyState == State::TRIPPED;
  const bool fastBlink = (now / 250) % 2 == 0;
  const bool slowBlink = (now / 500) % 2 == 0;
  bool redOn = false, yellowOn = false, greenOn = false;
  if (isTripped)                          redOn = ackReady || fastBlink;
  else if (safetyState == State::WARNING) yellowOn = true;
  else if (!brokerConnected)              yellowOn = slowBlink;
  else                                    greenOn = true;
  digitalWrite(LED_RED, redOn);
  digitalWrite(LED_YELLOW, yellowOn);
  digitalWrite(LED_GREEN, greenOn);

  const uint16_t toneHz = (isTripped && tripCause != Cause::BOOT && fastBlink) ? ALARM_HZ : 0;
  if (toneHz != currentBuzzerHz) { ledcWriteTone(BUZZER_CHANNEL, toneHz); currentBuzzerHz = toneHz; }
}

static void publishSnapshot() {
  Snapshot snapshot;
  snapshot.state          = safetyState;
  snapshot.cause          = tripCause;
  snapshot.tripValue      = tripValue;
  snapshot.tripLimit      = tripLimit;
  snapshot.ready          = ackReady;
  snapshot.notReadyReason = ackReady ? "" : notReadyReason;
  snapshot.sensorOk       = sensorOk;
  snapshot.tiltDeg        = tiltDeg;
  snapshot.vibRms         = vibRms;
  snapshot.peakDynamicG   = peakDynamicG;
  writeSnapshot(snapshot);
  peakDynamicG = 0;
}

void safetyTask(void*) {
  esp_task_wdt_add(nullptr);   // the hardware watchdog now watches this task
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastCycleStartUs = micros();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));   // fixed 5 ms period
    const uint32_t cycleStartUs = micros();
    float dt = (cycleStartUs - lastCycleStartUs) * 1e-6f;
    lastCycleStartUs = cycleStartUs;
    if (dt <= 0 || dt > 0.05f) dt = SAMPLE_PERIOD_MS / 1000.0f;
    const uint32_t now = millis();

    const bool windowDone = sensorStep(dt, now);
    detectStep(now, windowDone);
    buttonStep(now);
    outputStep(now);
    publishSnapshot();
    esp_task_wdt_reset();
  }
}

void safetyBeginOutputs() {
  for (uint8_t pin : {LED_RED, LED_YELLOW, LED_GREEN}) pinMode(pin, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  ledcSetup(BUZZER_CHANNEL, 2000, 10);
  ledcAttachPin(IoTPins::BUZZER, BUZZER_CHANNEL);
  pinMode(BTN_ACK, INPUT_PULLUP);
  pinMode(BTN_ESTOP, INPUT_PULLUP);
}

// Average 1 s of data while the device sits still: gyro bias and the starting "up".
static void calibrateAtBoot() {
  Vec3 accelSum{0, 0, 0}, gyroSum{0, 0, 0};
  int goodSamples = 0;
  for (int i = 0; i < VIB_WINDOW_SAMPLES; i++) {
    uint8_t sample[MPU_SAMPLE_BYTES];
    if (mpuReadSample(sample)) {
      Vec3 accel, gyro;
      decodeRaw(sample, accel, gyro);
      accelSum = vadd(accelSum, accel);
      gyroSum = vadd(gyroSum, gyro);
      goodSamples++;
    }
    delay(SAMPLE_PERIOD_MS);
  }
  if (goodSamples == 0) return;
  gyroBias = vscale(gyroSum, 1.0f / goodSamples);
  upVector = vunit(vscale(accelSum, 1.0f / goodSamples));
  filterReady = true;
}

void safetyBeginSensors() {
  sensorOk = mpuConfigure();
  if (sensorOk) {
    oledMessage("Calibrating...", "Keep device still");
    calibrateAtBoot();
  } else {
    Serial.println("ERR MPU-6050 not responding (check SDA/SCL wiring). Staying tripped.");
    failedReads = SENSOR_MAX_FAILS;
  }
  if (!loadUpright(uprightRef) && filterReady) {   // first boot: the current orientation is upright
    uprightRef = upVector;
    saveUpright(uprightRef);
  }
  tripAtMs = normalSinceMs = millis();   // start tripped (cause BOOT) until the first ACK
}
