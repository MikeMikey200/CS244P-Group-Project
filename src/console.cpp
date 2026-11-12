// =============================================================================
//  Serial console (see console.h). Type commands in the serial monitor at
//  115200 baud. Read-only apart from CAL and TRIP, and even those only set a
//  flag that the safety task acts on: only the safety task changes the safety
//  state. There is no command to reset a trip.
// =============================================================================
#include <Arduino.h>
#include "console.h"
#include "config.h"
#include "types.h"
#include "settings.h"
#include "shared.h"
#include "network.h"
#include "controllers.h"

// A normal reply, or an error starting with "ERR"
static void reply(const String& msg) { Serial.println(msg); }
static void error(const String& msg) { Serial.print("ERR "); Serial.println(msg); }

// HELP, also printed once at boot
void consolePrintHelp() {
  Serial.println("Commands (case-insensitive):");
  Serial.println("  HELP                 this list");
  Serial.println("  STATUS               state, readings, network");
  Serial.println("  LIMITS               show trip limits (set them in pi/device_limits.json)");
  Serial.println("  CAL                  take the current orientation as 'upright'");
  Serial.println("  TRIP                 manual trip (same as the E-stop button)");
  Serial.println("  READ ACCEL           accelerometer x y z in g");
  Serial.println("  READ TEMP            BMP280 temperature (C) and pressure (hPa)");
  Serial.println("Reset a trip with the ACK button on the device (button 1).");
}

// LIMITS: each limit with its unit and allowed range
static void printLimits() {
  const Limits L = readLimits();
  for (const auto& f : LIMIT_FIELDS) {
    Serial.printf("  %-14s = %8.3f %-8s (allowed %.2f..%.2f)\n", f.key, L.*f.member, f.unit, f.lo, f.hi);
  }
}

// STATUS: state, live readings, network, and the controllers that checked in
static void printStatus() {
  const Snapshot s = readSnapshot(false);
  const NetStatus net = networkStatus();
  Serial.printf("Device %s  fw %s  up %lu s\n", deviceId, FW_VERSION, (unsigned long)(millis() / 1000));
  Serial.printf("State %s", stateName(s.state));
  if (s.state == State::TRIPPED) {
    Serial.printf("  cause %s  for %lu s  %s", causeName(s.cause),
                  (unsigned long)((millis() - s.tripAtMs) / 1000),
                  s.ready ? "(ready: press ACK)" : "(not ready)");
    if (!s.ready) Serial.printf(" waiting on %s", s.notReadyWhy);
  }
  Serial.println();
  Serial.printf("Tilt %.1f deg  Vib %.3f g  Dyn %.2f g  Sensor %s  Trips %lu\n",
                s.tiltDeg, s.vibRms, s.dynG, s.sensorOk ? "OK" : "FAULT", (unsigned long)s.tripCount);
  Serial.printf("WiFi %s  MQTT %s  queued events %d  dropped %lu\n",
                net.wifi ? "up" : "down",
                net.mqtt ? "up" : "down",
                net.queuedEvents, (unsigned long)net.droppedEvents);

  CtrlInfo list[MAX_CONTROLLERS];
  const int n = controllersList(list, MAX_CONTROLLERS);
  if (n == 0) {
    Serial.println("Controllers: none checked in");
    return;
  }
  Serial.printf("Controllers (%d):", n);
  for (int i = 0; i < n; i++) {
    Serial.printf("  %s %s %lus ago", list[i].name, ctrlStateName(list[i].state),
                  (unsigned long)((millis() - list[i].lastMs) / 1000));
  }
  Serial.println();
}

// Split a line into up to maxTok words separated by spaces. Returns the word count.
static int tokenize(const String& line, String tok[], int maxTok) {
  int n = 0; int i = 0; const int L = line.length();
  while (i < L && n < maxTok + 1) {
    while (i < L && line[i] == ' ') i++;
    if (i >= L) break;
    int j = i;
    while (j < L && line[j] != ' ') j++;
    if (n < maxTok) tok[n] = line.substring(i, j);
    n++; i = j;
  }
  return n;   // may be maxTok+1: "too many words"
}

// Run one command line. CAL and TRIP set a flag that the safety task picks
// up within 5 ms.
static void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;

  String t[3];
  const int n = tokenize(line, t, 3);
  if (n > 3) { error("too many words. Type HELP"); return; }

  if (t[0] == "HELP"   && n == 1) { consolePrintHelp(); return; }
  if (t[0] == "STATUS" && n == 1) { printStatus();      return; }
  if (t[0] == "LIMITS" && n == 1) { printLimits();      return; }

  if (t[0] == "CAL" && n == 1) {
    reqCalibrate = true;
    reply("OK calibrating: current orientation becomes upright");
    return;
  }

  if (t[0] == "TRIP" && n == 1) {
    reqTripConsole = true;
    reply("OK manual trip");
    return;
  }

  if (t[0] == "READ" && n == 2 && t[1] == "ACCEL") {
    const Snapshot s = readSnapshot(false);
    if (!s.sensorOk) { error("MPU-6050 not responding"); return; }
    reply(String("ACCEL x=") + String(s.acc.x, 2) + " y=" + String(s.acc.y, 2) + " z=" + String(s.acc.z, 2) +
          " g |a|=" + String(vnorm(s.acc), 2) + " tilt=" + String(s.tiltDeg, 1) + " deg");
    return;
  }

  if (t[0] == "READ" && n == 2 && t[1] == "TEMP") {
    const Snapshot s = readSnapshot(false);
    if (!s.bmpOk) { error("BMP280 not found"); return; }
    reply(String("TEMP ") + String(s.tempC, 1) + " C PRESS " + String(s.pressHpa, 1) + " hPa");
    return;
  }

  error("unknown command '" + line + "'. Type HELP");
}

// Every loop(): read whatever has arrived without waiting; run a command at
// each newline.
void consolePoll() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleCommand(buf); buf = ""; continue; }
    if (buf.length() >= 60) { error("line too long (max 60 characters)"); buf = ""; continue; }
    buf += c;
  }
}
