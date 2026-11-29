#include "oled.h"
#include "iot_display.h"
#include "config.h"
#include "types.h"
#include "shared.h"
#include "network.h"

static bool displayOk = false;   // false: no display, and every function here does nothing

bool oledBegin() {
  displayOk = iotInitDisplay();
  return displayOk;
}

void oledMessage(const char* line1, const char* line2) {
  if (displayOk) iotDisplayLines(line1, line2);
}

// Device and state, trip cause, readings against their limits, what to do next, network.
void oledDraw() {
  if (!displayOk) return;
  const Snapshot snap = readSnapshot(false);
  auto& display = iotDisplay();
  char line[40];
  display.clearDisplay();
  display.setTextWrap(false);
  display.setCursor(0, 0);

  snprintf(line, sizeof line, "%-12.12s%9s", deviceId, stateName(snap.state));
  display.println(line);
  line[0] = '\0';
  if (snap.state == State::TRIPPED && isnan(snap.tripValue)) snprintf(line, sizeof line, ">> %s", causeName(snap.cause));
  else if (snap.state == State::TRIPPED) snprintf(line, sizeof line, ">> %s %.2f/%.2f", causeName(snap.cause), snap.tripValue, snap.tripLimit);
  display.println(line);
  snprintf(line, sizeof line, "Tilt %5.1f /%5.1f deg", snap.tiltDeg, TILT_LIMIT_DEG);  display.println(line);
  snprintf(line, sizeof line, "Vib  %5.3f /%5.3f g", snap.vibRms, VIB_LIMIT_G);        display.println(line);
  snprintf(line, sizeof line, "Hit  %5.2f /%5.2f g", snap.peakDynamicG, IMPACT_LIMIT_G); display.println(line);

  line[0] = '\0';
  if (snap.state == State::TRIPPED) snprintf(line, sizeof line, snap.ready ? "Press ACK to reset" : "Wait: %s", snap.notReadyReason);
  else if (snap.state == State::WARNING) snprintf(line, sizeof line, "Warning: near limit");
  else if (!snap.sensorOk) snprintf(line, sizeof line, "SENSOR FAULT");
  display.println(line);
  snprintf(line, sizeof line, "WiFi:%c MQTT:%c", wifiConnected() ? 'Y' : 'N', mqttConnected() ? 'Y' : 'N');
  display.println(line);
  display.display();
}
