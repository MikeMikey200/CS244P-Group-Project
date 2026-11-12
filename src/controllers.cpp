// =============================================================================
//  The controllers that depend on this ESP32 (see controllers.h). network.cpp
//  passes in every ctrl/<name>/heartbeat and ctrl/<name>/status message; this
//  file keeps each controller's latest state and marks it LOST when it goes
//  quiet. For display only: nothing here affects the safety state.
// =============================================================================
#include "controllers.h"
#include "config.h"
#include "network.h"   // deviceId

// Fixed-size table, so nothing is allocated at run time. Order doesn't matter.
static CtrlInfo table[MAX_CONTROLLERS];
static int count = 0;

// Name for the console
const char* ctrlStateName(CtrlState s) {
  switch (s) {
    case CtrlState::RUN:      return "RUN";
    case CtrlState::PAUSED:   return "PAUSED";
    case CtrlState::SHUTDOWN: return "SHUTDOWN";
    default:                  return "LOST";
  }
}

// Every controller message carries "devices": the ESP32s it depends on.
static bool dependsOnThisDevice(JsonDocument& doc) {
  for (JsonVariantConst v : doc["devices"].as<JsonArrayConst>()) {
    if (strcmp(v | "", deviceId) == 0) return true;
  }
  return false;
}

// Index of the controller with this name, or -1
static int find(const char* name) {
  for (int i = 0; i < count; i++) if (strcmp(table[i].name, name) == 0) return i;
  return -1;
}

static void removeAt(int i) { table[i] = table[--count]; }   // order doesn't matter

// A slot for a new controller. When the table is full, reuse the one that has
// been LOST the longest. Returns -1 if there is no room.
static int add(const char* name) {
  int i = -1;
  if (count < MAX_CONTROLLERS) {
    i = count++;
  } else {
    const uint32_t now = millis();
    for (int j = 0; j < count; j++) {
      if (table[j].state == CtrlState::LOST && (i < 0 || now - table[j].lastMs > now - table[i].lastMs)) i = j;
    }
    if (i < 0) {
      Serial.printf("[CTRL] already tracking %d controllers: ignoring %s\n", MAX_CONTROLLERS, name);
      return -1;
    }
  }
  strlcpy(table[i].name, name, sizeof table[i].name);
  return i;
}

// One message from controller <name>: work out its new state and log changes.
// STOPPED (closed with Ctrl-C), or no longer listing this ESP32, removes it.
void controllersOnMessage(const char* name, bool isStatus, JsonDocument& doc) {
  const char* state = doc["state"] | "";
  int i = find(name);

  if (!dependsOnThisDevice(doc)) {            // not ours, or not any more
    if (i >= 0) {
      Serial.printf("[CTRL] %s no longer depends on this device\n", name);
      removeAt(i);
    }
    return;
  }
  if (strcmp(state, "STOPPED") == 0) {        // left on purpose (Ctrl-C): forget it
    if (i >= 0) {
      Serial.printf("[CTRL] %s stopped (closed by its user)\n", name);
      removeAt(i);
    }
    return;
  }

  CtrlState next;
  if      (strcmp(state, "RUN") == 0)      next = CtrlState::RUN;
  else if (strcmp(state, "PAUSED") == 0)   next = CtrlState::PAUSED;
  else if (strcmp(state, "ONLINE") == 0)   next = CtrlState::PAUSED;   // just (re)connected; heartbeats follow
  else if (strcmp(state, "SHUTDOWN") == 0) next = CtrlState::SHUTDOWN;
  else if (strcmp(state, "OFFLINE") == 0)  next = CtrlState::LOST;     // its last will: it vanished
  else return;

  const bool isNew = i < 0;
  if (isNew && (i = add(name)) < 0) return;
  CtrlInfo& c = table[i];
  // A retained ONLINE arrives whenever we reconnect; don't let it hide a running job.
  if (isStatus && !isNew && next == CtrlState::PAUSED && strcmp(state, "ONLINE") == 0 &&
      (c.state == CtrlState::RUN || c.state == CtrlState::PAUSED)) {
    next = c.state;
  }
  c.lastMs = millis();
  if (isNew || c.state != next) {
    switch (next) {
      case CtrlState::RUN:      Serial.printf("[CTRL] %s running\n", name); break;
      case CtrlState::PAUSED:   Serial.printf("[CTRL] %s checked in, job paused\n", name); break;
      case CtrlState::SHUTDOWN: Serial.printf("[CTRL] %s confirmed it SHUT DOWN (after %s)\n", name,
                                              doc["cause"] | "a trip"); break;
      case CtrlState::LOST:     Serial.printf("[CTRL] %s lost (disconnected)\n", name); break;
    }
  }
  c.state = next;
}

// Every loop(): a controller that was checking in but has been silent for
// CTRL_TIMEOUT_MS is LOST (the yellow LED blinks).
void controllersSweep() {
  const uint32_t now = millis();
  for (int i = 0; i < count; i++) {
    CtrlInfo& c = table[i];
    if ((c.state == CtrlState::RUN || c.state == CtrlState::PAUSED) && now - c.lastMs > CTRL_TIMEOUT_MS) {
      c.state = CtrlState::LOST;
      Serial.printf("[CTRL] %s lost (no check-in for %lu s)\n", c.name, (unsigned long)(CTRL_TIMEOUT_MS / 1000));
    }
  }
}

// How many controllers are in each state
CtrlCounts controllersCount() {
  CtrlCounts n;
  for (int i = 0; i < count; i++) {
    switch (table[i].state) {
      case CtrlState::RUN:      n.run++;    break;
      case CtrlState::PAUSED:   n.paused++; break;
      case CtrlState::SHUTDOWN: n.off++;    break;
      case CtrlState::LOST:     n.lost++;   break;
    }
  }
  return n;
}

// A copy of the table, for the STATUS command
int controllersList(CtrlInfo* out, int max) {
  const int n = count < max ? count : max;
  for (int i = 0; i < n; i++) out[i] = table[i];
  return n;
}
