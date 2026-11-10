#pragma once
// =============================================================================
//  Trip limits and the "upright" reference, and saving both to flash (NVS) so
//  they survive a reboot. The Pi sets the limits over MQTT (network.cpp); the
//  CAL console command sets the upright reference (safety.cpp).
//  Flash is only used from setup() and loop(), never from the safety task.
// =============================================================================
#include <Arduino.h>
#include "types.h"

// Trip limits. All floats so one table can parse, validate and print them.
// The Pi pushes these over MQTT (keys below), and they are saved to flash.
constexpr uint32_t LIMITS_MAGIC = 0x5AFE0001;
struct Limits {
  uint32_t magic        = LIMITS_MAGIC;
  float tiltDeg         = 25.0f;   // trip when tilt from upright exceeds this...
  float tiltHoldMs      = 1000;    // ...continuously for this long
  float vibRmsG         = 0.50f;   // trip when 1-s vibration RMS exceeds this...
  float vibWindows      = 3;       // ...for this many 1-s windows in a row
  float impactG         = 2.5f;    // trip when dynamic acceleration exceeds this...
  float impactSamples   = 2;       // ...for this many 5-ms samples in a row
  float warnFraction    = 0.7f;    // early warning above this fraction of any limit
};

struct LimitField {
  const char* key;       // JSON key used by the Pi
  const char* unit;
  float Limits::*member;
  float lo, hi;          // accepted range; anything else is rejected
  bool integer;
};
// pi/hub.py (DEFAULT_LIMITS, LIMIT_RANGES) must use the same keys and ranges.
constexpr LimitField LIMIT_FIELDS[] = {
  {"tiltLimitDeg",  "deg",     &Limits::tiltDeg,       2.0f,  90.0f,    false},
  {"tiltHoldMs",    "ms",      &Limits::tiltHoldMs,    0.0f,  10000.0f, true},
  {"vibLimitG",     "g rms",   &Limits::vibRmsG,       0.02f, 4.0f,     false},
  {"vibWindows",    "windows", &Limits::vibWindows,    1.0f,  30.0f,    true},
  {"impactLimitG",  "g",       &Limits::impactG,       0.5f,  7.5f,     false},
  {"impactSamples", "samples", &Limits::impactSamples, 1.0f,  20.0f,    true},
  {"warnFraction",  "",        &Limits::warnFraction,  0.3f,  0.99f,    false},
};

void settingsBegin();      // setup(): open flash and load the limits (defaults if none are saved)

// Validate, apply and save new limits; logs a CONFIG or CONFIG_REJECTED event.
bool applyLimits(const Limits& cand, const char* source);

bool loadUpright(Vec3& ref);         // false if none is saved (or it looks corrupted)
void saveUpright(const Vec3& ref);
void saveUprightIfNew();             // loop(): save the reference made by a CAL command
