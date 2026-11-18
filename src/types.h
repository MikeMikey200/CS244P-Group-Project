#pragma once
// =============================================================================
//  Types used by more than one file: device states, trip causes, events,
//  3-D vectors, and the Snapshot the safety task shares with everything else.
// =============================================================================
#include <Arduino.h>
#include <math.h>

// NORMAL and WARNING let the equipment run; TRIPPED locks it out until ACK.
enum class State : uint8_t { NORMAL, WARNING, TRIPPED };
// Why it tripped. BOOT: just started, waiting for the first ACK. SENSOR: the
// MPU-6050 stopped answering or its data froze. MANUAL: the E-stop button or
// the console's TRIP command.
enum class Cause : uint8_t { NONE, BOOT, TILT, VIBRATION, IMPACT, SENSOR, MANUAL };
// Events published on iot/<id>/event and printed on the console
enum class EvType : uint8_t { BOOT, TRIP, ACK, ACK_REJECTED, WARNING, SENSOR_RECOVERED,
                              CALIBRATED, CONFIG, CONFIG_REJECTED };

// Names used in MQTT messages, on the console and on the OLED
inline const char* stateName(State s) {
  switch (s) {
    case State::NORMAL:  return "NORMAL";
    case State::WARNING: return "WARNING";
    default:             return "TRIPPED";
  }
}
inline const char* causeName(Cause c) {
  switch (c) {
    case Cause::BOOT:      return "BOOT";
    case Cause::TILT:      return "TILT";
    case Cause::VIBRATION: return "VIBRATION";
    case Cause::IMPACT:    return "IMPACT";
    case Cause::SENSOR:    return "SENSOR";
    case Cause::MANUAL:    return "MANUAL";
    default:               return "NONE";
  }
}
inline const char* evName(EvType t) {
  switch (t) {
    case EvType::BOOT:             return "BOOT";
    case EvType::TRIP:             return "TRIP";
    case EvType::ACK:              return "ACK";
    case EvType::ACK_REJECTED:     return "ACK_REJECTED";
    case EvType::WARNING:          return "WARNING";
    case EvType::SENSOR_RECOVERED: return "SENSOR_RECOVERED";
    case EvType::CALIBRATED:       return "CALIBRATED";
    case EvType::CONFIG:           return "CONFIG";
    default:                       return "CONFIG_REJECTED";
  }
}

// ------------------------------ 3-D vector math ------------------------------
struct Vec3 { float x, y, z; };
inline Vec3  vadd(Vec3 a, Vec3 b)    { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3  vsub(Vec3 a, Vec3 b)    { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3  vscale(Vec3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
inline float vdot(Vec3 a, Vec3 b)    { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float vnorm(Vec3 a)           { return sqrtf(vdot(a, a)); }
inline Vec3  vcross(Vec3 a, Vec3 b)  { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline Vec3  vunit(Vec3 a) {
  const float n = vnorm(a);
  return n > 1e-6f ? vscale(a, 1.0f / n) : Vec3{0, 0, 1};
}

// Something worth reporting. Created by either task, published by loop().
struct Event {
  EvType   type;
  Cause    cause;      // TRIP / ACK: the trip cause
  float    value;      // measured value (NaN if none)
  float    limit;      // limit it was compared with (NaN if none)
  uint32_t atMs;       // millis() when it happened
  uint32_t ackMs;      // ACK: time from trip to acknowledgement
  char     detail[32]; // reset reason, why an ACK was refused, bad config key...
};

// What the safety task publishes for everyone else to read (see shared.h).
struct Snapshot {
  State       state       = State::TRIPPED;
  Cause       cause       = Cause::BOOT;
  float       tripValue   = NAN, tripLimit = NAN;
  uint32_t    tripAtMs    = 0;
  Cause       warnCause   = Cause::NONE;     // WARNING: the reading closest to its limit
  float       warnValue   = NAN, warnLimit = NAN;
  bool        ready       = false;  // conditions normal long enough for ACK to reset
  const char* notReadyWhy = "SETTLING";
  uint32_t    rejectAtMs  = 0;      // last refused ACK press
  bool        sensorOk    = false;
  float       tiltDeg = 0, vibRms = 0, dynG = 0;
  float       peakDynG    = 0;      // max dynamic acceleration since the last heartbeat
  Vec3        acc{0, 0, 0};
  bool        bmpOk       = false;
  float       tempC = NAN, pressHpa = NAN;
  uint32_t    tripCount   = 0;      // trips since boot (boot itself not counted)
  uint32_t    maxCycleUs  = 0;      // slowest safety cycle since the last heartbeat
};
