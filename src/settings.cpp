// =============================================================================
//  Trip limits and the upright reference in flash (see settings.h): the
//  ESP32's NVS storage through the Preferences library, namespace "safety",
//  keys "limits" and "ref". Called from setup() and loop() only.
// =============================================================================
#include <Preferences.h>
#include "settings.h"
#include "shared.h"

static Preferences prefs;

// Returns the JSON key of the first bad field, or nullptr if every field is in range.
static const char* invalidLimitField(const Limits& L) {
  for (const auto& f : LIMIT_FIELDS) {
    const float v = L.*f.member;
    if (!(v >= f.lo && v <= f.hi)) return f.key;  // also catches NaN
  }
  return nullptr;
}
// True if nothing changed (then the flash write is skipped)
static bool sameLimits(const Limits& a, const Limits& b) {
  for (const auto& f : LIMIT_FIELDS) if (a.*f.member != b.*f.member) return false;
  return true;
}

// The whole Limits struct as one blob. settingsBegin() checks its size and
// magic number, so a blob saved by a different firmware layout is ignored.
static void saveLimits(const Limits& L) { prefs.putBytes("limits", &L, sizeof L); }

// Saved limits if they're valid, otherwise the defaults from settings.h
void settingsBegin() {
  prefs.begin("safety", false);
  Limits L;
  if (prefs.getBytesLength("limits") == sizeof L &&
      prefs.getBytes("limits", &L, sizeof L) == sizeof L &&
      L.magic == LIMITS_MAGIC && !invalidLimitField(L)) {
    Serial.println("Limits loaded from flash");
  } else {
    L = Limits();
    Serial.println("Using default limits");
  }
  writeLimits(L);
}

// Validate, apply and persist new limits. Used for limits sent by the Pi.
bool applyLimits(const Limits& cand, const char* source) {
  if (const char* bad = invalidLimitField(cand)) {
    char msg[32];
    snprintf(msg, sizeof msg, "%s out of range", bad);
    pushEvent(EvType::CONFIG_REJECTED, Cause::NONE, NAN, NAN, msg);
    return false;
  }
  if (sameLimits(cand, readLimits())) return true;   // nothing changed: skip flash write
  writeLimits(cand);
  saveLimits(cand);
  pushEvent(EvType::CONFIG, Cause::NONE, NAN, NAN, source);
  return true;
}

// The saved upright direction must be a unit vector; anything else counts as corrupted.
bool loadUpright(Vec3& ref) {
  Vec3 r;
  if (prefs.getBytesLength("ref") == sizeof r && prefs.getBytes("ref", &r, sizeof r) == sizeof r &&
      fabsf(vnorm(r) - 1.0f) < 0.05f) {
    ref = r;
    return true;
  }
  return false;
}

void saveUpright(const Vec3& ref) { prefs.putBytes("ref", &ref, sizeof ref); }

// loop(): save the reference from a CAL command. Flash writes can take
// milliseconds, so the safety task never does them itself.
void saveUprightIfNew() {
  Vec3 r;
  if (takeNewUpright(r)) saveUpright(r);
}
