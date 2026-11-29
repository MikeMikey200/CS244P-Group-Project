#pragma once
#include <Arduino.h>
#include <math.h>

// NORMAL and WARNING let the equipment run; TRIPPED locks it out until ACK.
enum class State : uint8_t { NORMAL, WARNING, TRIPPED };
enum class Cause : uint8_t { NONE, BOOT, TILT, VIBRATION, IMPACT, SENSOR, MANUAL };
enum class EvType : uint8_t { BOOT, TRIP, ACK, WARNING, CALIBRATED };

inline const char* stateName(State state) {
  static const char* names[] = {"NORMAL", "WARNING", "TRIPPED"};
  return names[(int)state];
}
inline const char* causeName(Cause cause) {
  static const char* names[] = {"NONE", "BOOT", "TILT", "VIBRATION", "IMPACT", "SENSOR", "MANUAL"};
  return names[(int)cause];
}
inline const char* evName(EvType type) {
  static const char* names[] = {"BOOT", "TRIP", "ACK", "WARNING", "CALIBRATED"};
  return names[(int)type];
}

struct Vec3 { float x, y, z; };
inline Vec3  vadd(Vec3 a, Vec3 b)    { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3  vsub(Vec3 a, Vec3 b)    { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3  vscale(Vec3 a, float factor) { return {a.x * factor, a.y * factor, a.z * factor}; }
inline float vdot(Vec3 a, Vec3 b)    { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float vnorm(Vec3 a)           { return sqrtf(vdot(a, a)); }
inline Vec3  vcross(Vec3 a, Vec3 b)  { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline Vec3  vunit(Vec3 a) {
  const float length = vnorm(a);
  return length > 1e-6f ? vscale(a, 1.0f / length) : Vec3{0, 0, 1};
}

// Something to report. The safety task creates it; loop() sends it.
struct Event {
  EvType   type;
  Cause    cause;
  float    value;      // NaN if none
  float    limit;      // NaN if none
  uint32_t ackMs;      // ACK: time from trip to acknowledgement
  char     detail[16];
};

// What the safety task shares with loop() every cycle. Starts tripped.
struct Snapshot {
  State       state          = State::TRIPPED;
  Cause       cause          = Cause::BOOT;
  float       tripValue      = NAN, tripLimit = NAN;
  bool        ready          = false;   // ACK would reset now
  const char* notReadyReason = "SETTLING";
  bool        sensorOk       = false;
  float       tiltDeg = 0, vibRms = 0;
  float       peakDynamicG   = 0;       // highest impact since the last heartbeat
};
