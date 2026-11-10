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
static bool sameLimits(const Limits& a, const Limits& b) {
  for (const auto& f : LIMIT_FIELDS) if (a.*f.member != b.*f.member) return false;
  return true;
}

static void saveLimits(const Limits& L) { prefs.putBytes("limits", &L, sizeof L); }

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

void saveUprightIfNew() {
  Vec3 r;
  if (takeNewUpright(r)) saveUpright(r);
}
