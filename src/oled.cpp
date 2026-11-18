// =============================================================================
//  The status screen (see oled.h), redrawn 5 times a second by loop().
//  128x64 pixels = 8 lines of 21 characters:
//    1  device id and state             5  impact peak / limit
//    2  trip or warning cause,          6  what to do next (ACK, wait, ...)
//       value / limit (">>" / "!!")
//    3  tilt / limit                    7  Wi-Fi, MQTT, controllers
//    4  vibration / limit               8  temperature, trip count
// =============================================================================
#include <WiFi.h>
#include "oled.h"
#include "iot_display.h"
#include "config.h"
#include "types.h"
#include "settings.h"
#include "shared.h"
#include "network.h"

// false if the display didn't start: then every function here does nothing
static bool displayOk = false;

bool oledBegin() {
  displayOk = iotInitDisplay();
  return displayOk;
}

// Two lines of text during boot, e.g. "Calibrating..."
void oledMessage(const char* line1, const char* line2) {
  if (displayOk) iotDisplayLines(line1, line2);
}

// Shorter cause names, so the trip line fits the 21-character width
static const char* causeShort(Cause c) {
  switch (c) {
    case Cause::VIBRATION: return "VIB";
    case Cause::MANUAL:    return "E-STOP";
    default:               return causeName(c);
  }
}

// Redraw the whole screen from the latest Snapshot (layout at the top of this file)
void oledDraw() {
  if (!displayOk) return;
  const Snapshot s = readSnapshot(false);
  const Limits L = readLimits();
  const uint32_t now = millis();
  auto& d = iotDisplay();
  char ln[40];

  d.clearDisplay();
  d.setTextSize(1);
  d.setTextColor(SSD1306_WHITE);
  d.setTextWrap(false);
  d.setCursor(0, 0);

  snprintf(ln, sizeof ln, "%-12.12s%9s", deviceId, stateName(s.state));
  d.println(ln);
  if (s.state == State::TRIPPED) {
    if (isnan(s.tripValue) || isnan(s.tripLimit)) snprintf(ln, sizeof ln, ">> %s", causeShort(s.cause));
    else snprintf(ln, sizeof ln, ">> %s %.2f/%.2f", causeShort(s.cause), s.tripValue, s.tripLimit);
    d.println(ln);
  } else if (s.state == State::WARNING && s.warnCause != Cause::NONE) {
    snprintf(ln, sizeof ln, "!! %s %.2f/%.2f", causeShort(s.warnCause), s.warnValue, s.warnLimit);
    d.println(ln);
  } else {
    d.println();
  }
  snprintf(ln, sizeof ln, "Tilt %5.1f /%5.1f deg", s.tiltDeg, L.tiltDeg);   d.println(ln);
  snprintf(ln, sizeof ln, "Vib  %5.3f /%5.3f g", s.vibRms, L.vibRmsG);      d.println(ln);
  snprintf(ln, sizeof ln, "Hit  %5.2f /%5.2f g", s.peakDynG, L.impactG);    d.println(ln);

  if (s.state == State::TRIPPED) {
    if (s.rejectAtMs && now - s.rejectAtMs < REJECT_SHOW_MS) snprintf(ln, sizeof ln, "NOT SAFE: %s", s.notReadyWhy);
    else if (s.ready) snprintf(ln, sizeof ln, "Press ACK to reset");
    else snprintf(ln, sizeof ln, "Wait: %s", s.notReadyWhy);
  } else if (s.state == State::WARNING) {
    snprintf(ln, sizeof ln, "Warning: near limit");
  } else if (!s.sensorOk) {
    snprintf(ln, sizeof ln, "SENSOR FAULT");
  } else {
    ln[0] = '\0';
  }
  d.println(ln);

  // Controllers: "Ctl:2/3" = 2 of the 3 known are checking in. After a hazard
  // trip, "Off:2/3" = 2 of them have confirmed they shut down.
  const NetStatus net = networkStatus();
  const bool hazardTrip = s.state == State::TRIPPED && s.cause != Cause::BOOT;
  snprintf(ln, sizeof ln, "WiFi:%c MQTT:%c %s:%d/%d",
           net.wifi ? 'Y' : 'N',
           net.mqtt ? 'Y' : 'N',
           hazardTrip ? "Off" : "Ctl",
           hazardTrip ? net.ctrl.off : net.ctrl.connected(),
           net.ctrl.known());
  d.println(ln);

  if (s.bmpOk && !isnan(s.tempC)) snprintf(ln, sizeof ln, "%.1fC  trips:%lu", s.tempC, (unsigned long)s.tripCount);
  else snprintf(ln, sizeof ln, "trips:%lu", (unsigned long)s.tripCount);
  d.println(ln);
  d.display();
}
