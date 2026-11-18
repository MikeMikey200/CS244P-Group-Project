// =============================================================================
//  The safety task. Every 5 ms:
//    sensorStep  read the MPU-6050; tilt (complementary filter), impact
//                (acceleration minus gravity), vibration (RMS per 1-s window);
//                a missing or frozen sensor trips
//    detectStep  compare with the limits; trip, warn, and decide whether
//                conditions are normal long enough for ACK to reset
//    buttonStep  ACK and E-stop buttons, plus CAL / TRIP from the console
//    outputStep  LEDs, buzzer
//    then share a Snapshot of the results with loop() (shared.h).
//  All variables in this file belong to the safety task. Nothing else
//  touches them after setup().
// =============================================================================
#include <Arduino.h>
#include <Adafruit_BMP280.h>
#include <esp_task_wdt.h>
#include <math.h>
#include "safety.h"
#include "config.h"
#include "types.h"
#include "settings.h"
#include "shared.h"
#include "mpu6050.h"
#include "oled.h"

// ================================== BUZZER ===================================
constexpr int BUZZER_CH = 4;                                     // LEDC channel for the buzzer tone

// ============================ SAFETY TASK STATE ==============================
// Optional BMP280: enclosure temperature and pressure, for the heartbeat.
static Adafruit_BMP280 bmp(&Wire);

// Trip state. sfLim is this task's copy of the limits, refreshed every cycle.
static Limits   sfLim;
static State    sfState     = State::TRIPPED;   // fail safe: always start tripped
static Cause    sfCause     = Cause::BOOT;
static float    sfTripValue = NAN, sfTripLimit = NAN;
static uint32_t sfTripAtMs  = 0;
static uint32_t sfTripCount = 0;
static uint32_t sfRejectAtMs = 0;

// Tilt filter and the latest readings
static Vec3  gyroBias{0, 0, 0};
static Vec3  up{0, 0, 1};        // filtered "up" direction in the sensor's frame (unit vector)
static Vec3  upRef{0, 0, 1};     // what "upright" looks like; set by CAL, saved in flash
static bool  filterInit = false;
static Vec3  accG{0, 0, 0};
static float tiltDeg = 0, dynG = 0, vibRms = 0, peakDynG = 0;

// Sensor health: failed reads in a row, identical samples in a row (frozen),
// and good samples in a row while recovering
static bool     sensorOk = false;
static uint16_t readFails = 0, frozenSamples = 0, goodRun = 0;
static uint8_t  lastRaw[MPU_SAMPLE_BYTES] = {0};
static uint32_t lastReinitMs = 0;

// Detection: how long each reading has been over its limit, since when
// conditions have been normal (for ACK), and the early-warning timers
static bool     tiltOver = false;
static uint32_t tiltOverSinceMs = 0;
static uint16_t vibOverWindows = 0;
static uint16_t impactRun = 0;
static float    impactPeak = 0;
static uint32_t normalSinceMs = 0;
static const char* notReadyWhy = "SETTLING";
static uint32_t warnLastMs = 0, lastWarnEventMs = 0;
static bool     warnEverSent = false;
// What the current warning is about: the reading that came closest to its
// limit (highest value / limit) since the warning started. NONE when not warning.
static Cause    warnCause = Cause::NONE;
static float    warnValue = NAN, warnLimit = NAN, warnRatio = 0;

// Running sums for the current 1-s vibration window (per axis: sum and sum of squares)
static double   vsx = 0, vsy = 0, vsz = 0, vsxx = 0, vsyy = 0, vszz = 0;
static uint16_t vibN = 0;

// BMP280 readings (once a second) and the slowest cycle time (for the heartbeat)
static bool     bmpOk = false;
static float    tempC = NAN, pressHpa = NAN;
static uint32_t lastBmpMs = 0;
static uint32_t maxCycleUs = 0;

// Buttons. count = samples in a row that the pin has disagreed with `down` (debouncing).
struct Button { uint8_t pin; uint8_t count; bool down; };
static Button btnAck{BTN_ACK, 0, false}, btnEstop{BTN_ESTOP, 0, false};

// What the buzzer was last set to, so it's only written on a change
static uint16_t buzzerHz = 0;

// ================================== STEPS ====================================
// Debounced press detection: true once, on the press.
static bool buttonPressed(Button& b) {
  const bool raw = digitalRead(b.pin) == LOW;  // INPUT_PULLUP, button to GND
  if (raw == b.down) { b.count = 0; return false; }
  if (++b.count < DEBOUNCE_SAMPLES) return false;
  b.count = 0;
  b.down = raw;
  return raw;
}

// Lock out: TRIPPED, plus a TRIP event, which is every controller's order to
// shut down. Only the first cause counts until the operator ACKs.
static void trip(Cause cause, float value, float limit, uint32_t now) {
  if (sfState == State::TRIPPED) return;   // first cause wins until ACK
  sfState = State::TRIPPED;
  sfCause = cause;
  sfTripValue = value;
  sfTripLimit = limit;
  sfTripAtMs = now;
  sfTripCount++;
  pushEvent(EvType::TRIP, cause, value, limit);
}

// Read the MPU, update tilt / impact / vibration. Returns true when a 1-s
// vibration window just finished.
static bool sensorStep(float dt, uint32_t now) {
  uint8_t raw[MPU_SAMPLE_BYTES];
  const bool readOk = mpuReadSample(raw);
  bool fresh = false;
  if (readOk) {
    readFails = 0;
    if (memcmp(raw, lastRaw, sizeof raw) == 0) {
      if (frozenSamples < 0xFFFF) frozenSamples++;
    } else {
      frozenSamples = 0;
      fresh = true;
    }
    memcpy(lastRaw, raw, sizeof raw);
  } else if (readFails < 0xFFFF) {
    readFails++;
  }

  // ---- sensor health: missing or frozen data is a fault, and a fault trips ----
  const bool faulty = readFails >= SENSOR_MAX_FAILS || frozenSamples >= SENSOR_FROZEN_SAMPLES;
  if (faulty) {
    goodRun = 0;
    if (sensorOk) {
      sensorOk = false;
      trip(Cause::SENSOR, readFails ? readFails : frozenSamples, NAN, now);
    }
    if (now - lastReinitMs >= 1000) {   // the chip may have reset or lost power: wake it again
      lastReinitMs = now;
      mpuConfigure();
      filterInit = false;
    }
  } else if (fresh && !sensorOk) {
    if (++goodRun >= SENSOR_RECOVER_SAMPLES) {
      sensorOk = true;
      pushEvent(EvType::SENSOR_RECOVERED);
    }
  } else if (!readOk) {
    goodRun = 0;
  }
  if (!readOk || !fresh) return false;  // no new data this cycle

  // ---- tilt: complementary filter on the "up" vector ----
  Vec3 gyroDps;
  decodeRaw(raw, accG, gyroDps);
  gyroDps = vsub(gyroDps, gyroBias);
  const float aMag = vnorm(accG);
  if (!filterInit) {
    if (aMag < 0.5f) return false;
    up = vscale(accG, 1.0f / aMag);
    filterInit = true;
  }
  // 1) Rotate "up" by what the gyro measured this step: d(up)/dt = up x omega
  const Vec3 w = vscale(gyroDps, DEG_TO_RAD * dt);
  Vec3 predicted = vadd(up, vcross(up, w));
  // 2) Pull it gently toward the accelerometer, but only when the accelerometer
  //    reads about 1 g (gravity alone). During a jolt it is ignored.
  if (aMag > ACCEL_TRUST_MIN_G && aMag < ACCEL_TRUST_MAX_G) {
    predicted = vadd(vscale(predicted, FILTER_ALPHA), vscale(accG, (1.0f - FILTER_ALPHA) / aMag));
  }
  up = vunit(predicted);
  tiltDeg = acosf(constrain(vdot(up, upRef), -1.0f, 1.0f)) * RAD_TO_DEG;

  // ---- impact: acceleration with gravity (1 g along "up") removed ----
  dynG = vnorm(vsub(accG, up));
  if (dynG > peakDynG) peakDynG = dynG;

  // ---- vibration: RMS of acceleration about its mean, per 1-s window ----
  vsx += accG.x; vsy += accG.y; vsz += accG.z;
  vsxx += (double)accG.x * accG.x; vsyy += (double)accG.y * accG.y; vszz += (double)accG.z * accG.z;
  if (++vibN < VIB_WINDOW_SAMPLES) return false;
  const double n = vibN;
  const double var = (vsxx / n - (vsx / n) * (vsx / n))
                   + (vsyy / n - (vsy / n) * (vsy / n))
                   + (vszz / n - (vsz / n) * (vsz / n));
  vibRms = var > 0 ? (float)sqrt(var) : 0.0f;
  vsx = vsy = vsz = vsxx = vsyy = vszz = 0;
  vibN = 0;
  return true;
}

// Compare the readings with the limits: trip, raise or clear the early
// warning, and track how long conditions have been normal (ACK needs
// ACK_STABLE_MS of normal readings).
static void detectStep(uint32_t now, bool windowDone) {
  const Limits& L = sfLim;

  if (sensorOk && filterInit) {
    // Tilt past the limit for tiltHoldMs
    if (tiltDeg > L.tiltDeg) {
      if (!tiltOver) { tiltOver = true; tiltOverSinceMs = now; }
      if (now - tiltOverSinceMs >= (uint32_t)L.tiltHoldMs) trip(Cause::TILT, tiltDeg, L.tiltDeg, now);
    } else {
      tiltOver = false;
    }

    // Vibration over the limit for vibWindows consecutive 1-s windows
    if (windowDone) {
      vibOverWindows = vibRms > L.vibRmsG ? vibOverWindows + 1 : 0;
      if (vibOverWindows >= L.vibWindows) trip(Cause::VIBRATION, vibRms, L.vibRmsG, now);
    }

    // Impact spike over the limit for impactSamples consecutive samples
    if (dynG > L.impactG) {
      impactRun++;
      if (dynG > impactPeak) impactPeak = dynG;
      if (impactRun >= L.impactSamples) trip(Cause::IMPACT, impactPeak, L.impactG, now);
    } else {
      impactRun = 0;
      impactPeak = 0;
    }

    // Early warning: any reading above warnFraction of its limit. If several
    // are, the one closest to its limit (highest value / limit) is named.
    Cause near = Cause::NONE;
    float value = 0, limit = 0, ratio = L.warnFraction;
    auto consider = [&](Cause c, float v, float lim) {
      if (v > ratio * lim) { near = c; value = v; limit = lim; ratio = v / lim; }
    };
    consider(Cause::TILT,      tiltDeg, L.tiltDeg);
    consider(Cause::VIBRATION, vibRms,  L.vibRmsG);
    consider(Cause::IMPACT,    dynG,    L.impactG);
    if (near != Cause::NONE) {
      warnLastMs = now;
      if (sfState == State::NORMAL) {
        sfState = State::WARNING;
        if (!warnEverSent || now - lastWarnEventMs >= WARN_EVENT_GAP_MS) {
          pushEvent(EvType::WARNING, Cause::NONE, value, limit, causeName(near));
          lastWarnEventMs = now;
          warnEverSent = true;
        }
      }
      // Keep the closest call of this warning, so a 10-ms impact spike stays
      // on the OLED for the whole WARN_HOLD_MS.
      if (sfState == State::WARNING && ratio > warnRatio) {
        warnCause = near; warnValue = value; warnLimit = limit; warnRatio = ratio;
      }
    }
  }
  if (sfState == State::WARNING && now - warnLastMs >= WARN_HOLD_MS) sfState = State::NORMAL;
  if (sfState != State::WARNING) { warnCause = Cause::NONE; warnValue = warnLimit = NAN; warnRatio = 0; }

  // Is it safe to reset? Everything normal, continuously, for ACK_STABLE_MS.
  const char* why = nullptr;
  if      (!sensorOk || !filterInit)              why = "SENSOR";
  else if (tiltDeg > L.tiltDeg * ACK_TILT_FRACTION) why = "TILT";
  else if (vibRms > L.vibRmsG)                    why = "VIBRATION";
  else if (dynG > L.impactG)                      why = "IMPACT";
  if (why) { normalSinceMs = now; notReadyWhy = why; }
  else if (now - normalSinceMs < ACK_STABLE_MS) notReadyWhy = "SETTLING";
}

// ACK resets a trip, but only when it's safe; otherwise it's refused and the
// OLED says why. E-stop and the console's TRIP trip at once; CAL takes the
// current orientation as upright.
static void buttonStep(uint32_t now) {
  const bool ready = (now - normalSinceMs >= ACK_STABLE_MS) && sensorOk && filterInit;

  if (buttonPressed(btnAck) && sfState == State::TRIPPED) {
    if (ready) {
      pushEvent(EvType::ACK, sfCause, NAN, NAN, "button", now - sfTripAtMs);
      sfState = State::NORMAL;
      sfCause = Cause::NONE;
      sfTripValue = sfTripLimit = NAN;
      tiltOver = false; vibOverWindows = 0; impactRun = 0; impactPeak = 0;
    } else {
      // Not safe yet: stay locked out, and say why on the OLED.
      sfRejectAtMs = now;
      pushEvent(EvType::ACK_REJECTED, sfCause, NAN, NAN, notReadyWhy);
    }
  }
  if (buttonPressed(btnEstop)) trip(Cause::MANUAL, NAN, NAN, now);
  if (reqTripConsole.exchange(false)) trip(Cause::MANUAL, NAN, NAN, now);

  if (reqCalibrate.exchange(false)) {
    if (sensorOk && filterInit) {
      upRef = up;
      tiltDeg = 0;
      shareNewUpright(upRef);   // loop() saves it to flash
      pushEvent(EvType::CALIBRATED, Cause::NONE, NAN, NAN, "console");
    } else {
      pushEvent(EvType::CALIBRATED, Cause::NONE, NAN, NAN, "FAILED: sensor not ready");
    }
  }
}

// LEDs and buzzer follow the state (LED meanings: see main.cpp).
static void outputStep(uint32_t now) {
  const bool tripped = sfState == State::TRIPPED;
  const bool ready   = (now - normalSinceMs >= ACK_STABLE_MS) && sensorOk && filterInit;
  const bool fast    = (now / 250) % 2 == 0;   // 2 Hz
  const bool slow    = (now / 500) % 2 == 0;   // 1 Hz

  // Only one LED at a time, most important first:
  //   tripped          red: flashing, or steady once it's safe to press ACK
  //   warning          yellow steady
  //   controller lost  yellow slow blink
  //   normal           green
  bool red = false, yellow = false, green = false;
  if (tripped)                         red = ready || fast;
  else if (sfState == State::WARNING)  yellow = true;
  else if (!ctrlLinkOk)                yellow = slow;
  else                                 green = true;
  digitalWrite(LED_RED,    red    ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_GREEN,  green  ? HIGH : LOW);

  // Beep while tripped by a real hazard. A reboot trips silently (red LED only),
  // so a reboot during an unattended run doesn't beep until someone arrives.
  const uint16_t hz = (tripped && sfCause != Cause::BOOT && fast) ? ALARM_HZ : 0;
  if (hz != buzzerHz) { ledcWriteTone(BUZZER_CH, hz); buzzerHz = hz; }
}

// Share this cycle's results with loop(), and pick up new limits from the Pi.
static void publishSnapshot(uint32_t now) {
  const bool ready = (now - normalSinceMs >= ACK_STABLE_MS) && sensorOk && filterInit;
  Snapshot s;
  s.state       = sfState;
  s.cause       = sfCause;
  s.tripValue   = sfTripValue;
  s.tripLimit   = sfTripLimit;
  s.tripAtMs    = sfTripAtMs;
  s.warnCause   = warnCause;
  s.warnValue   = warnValue;
  s.warnLimit   = warnLimit;
  s.ready       = ready;
  s.notReadyWhy = ready ? "" : notReadyWhy;
  s.rejectAtMs  = sfRejectAtMs;
  s.sensorOk    = sensorOk;
  s.tiltDeg     = tiltDeg;
  s.vibRms      = vibRms;
  s.dynG        = dynG;
  s.peakDynG    = peakDynG;
  s.acc         = accG;
  s.bmpOk       = bmpOk;
  s.tempC       = tempC;
  s.pressHpa    = pressHpa;
  s.tripCount   = sfTripCount;
  s.maxCycleUs  = maxCycleUs;
  writeSnapshot(s);
  sfLim = readLimits();
  peakDynG = 0;
  maxCycleUs = 0;
}

// =================================== TASK ====================================
// Runs forever, every SAMPLE_PERIOD_MS. vTaskDelayUntil keeps the period
// fixed however long a cycle takes, and dt (the real time since the last
// cycle) feeds the tilt filter.
void safetyTask(void*) {
  esp_task_wdt_add(nullptr);           // the hardware watchdog now watches this task
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastUs = micros();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    const uint32_t startUs = micros();
    float dt = (startUs - lastUs) * 1e-6f;
    lastUs = startUs;
    if (dt <= 0 || dt > 0.05f) dt = SAMPLE_PERIOD_MS / 1000.0f;
    const uint32_t now = millis();

    const bool windowDone = sensorStep(dt, now);
    detectStep(now, windowDone);
    buttonStep(now);
    outputStep(now);

    if (bmpOk && now - lastBmpMs >= 1000) {   // enclosure temperature, once a second
      lastBmpMs = now;
      tempC = bmp.readTemperature();
      pressHpa = bmp.readPressure() / 100.0f;
    }

    const uint32_t took = micros() - startUs;
    if (took > maxCycleUs) maxCycleUs = took;
    publishSnapshot(now);
    safetyCycles++;
    esp_task_wdt_reset();
  }
}

// ================================ BOOT SETUP =================================
// Outputs straight into the tripped state: red LED on, buzzer silent.
// Buttons use the internal pull-ups (pressed = LOW).
void safetyBeginOutputs() {
  for (uint8_t p : {LED_RED, LED_YELLOW, LED_GREEN}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  digitalWrite(LED_RED, HIGH);
  ledcSetup(BUZZER_CH, 2000, 10);
  ledcAttachPin(IoTPins::BUZZER, BUZZER_CH);
  ledcWrite(BUZZER_CH, 0);
  pinMode(BTN_ACK, INPUT_PULLUP);
  pinMode(BTN_ESTOP, INPUT_PULLUP);
}

// Average 1 s of data while the device sits still: gyro bias + starting "up".
static void calibrateAtBoot() {
  Vec3 aSum{0, 0, 0}, gSum{0, 0, 0};
  int n = 0;
  for (int i = 0; i < VIB_WINDOW_SAMPLES; i++) {
    uint8_t raw[MPU_SAMPLE_BYTES];
    if (mpuReadSample(raw)) {
      Vec3 a, g;
      decodeRaw(raw, a, g);
      aSum = vadd(aSum, a);
      gSum = vadd(gSum, g);
      n++;
    }
    delay(SAMPLE_PERIOD_MS);
  }
  if (n < VIB_WINDOW_SAMPLES / 2) { Serial.println("Boot calibration failed (sensor reads)"); return; }
  const Vec3 bias = vscale(gSum, 1.0f / n);
  if (fabsf(bias.x) < 10 && fabsf(bias.y) < 10 && fabsf(bias.z) < 10) {
    gyroBias = bias;
    Serial.printf("Gyro bias %.2f %.2f %.2f deg/s\n", bias.x, bias.y, bias.z);
  } else {
    Serial.println("Device moved during boot: gyro bias not calibrated");
  }
  up = vunit(vscale(aSum, 1.0f / n));
  filterInit = true;
}

// Sensors, boot calibration and the upright reference (see safety.h).
void safetyBeginSensors() {
  sfLim = readLimits();

  bmpOk = bmp.begin(IoTPins::BMP280_ADDR) || bmp.begin(0x77);
  Serial.println(bmpOk ? "BMP280 OK" : "BMP280 not found (optional)");

  uint8_t who = 0;
  sensorOk = mpuConfigure(&who);
  if (sensorOk) {
    Serial.printf("MPU-6050 OK, WHO_AM_I = 0x%02X%s\n", who, who == 0x68 ? "" : " (clone? still usable)");
    oledMessage("Calibrating...", "Keep device still");
    calibrateAtBoot();
    memset(lastRaw, 0, sizeof lastRaw);
  } else {
    Serial.println("ERR MPU-6050 not responding (check SDA/SCL wiring). Staying tripped.");
    readFails = SENSOR_MAX_FAILS;
  }

  Vec3 saved;
  if (loadUpright(saved)) {
    upRef = saved;
    Serial.printf("Upright reference loaded: %.2f %.2f %.2f\n", upRef.x, upRef.y, upRef.z);
  } else if (filterInit) {
    upRef = up;
    saveUpright(upRef);
    Serial.println("No upright reference stored: using the current orientation. Use CAL to redo.");
  }

  // Start tripped (cause BOOT); the operator must ACK once conditions are normal.
  sfTripAtMs = millis();
  normalSinceMs = millis();
}
