#pragma once
// =============================================================================
//  Wi-Fi and MQTT over TLS to the broker on the Raspberry Pi. Used from
//  setup() and loop() only; nothing here can delay the safety task.
// =============================================================================
#include <Arduino.h>
#include "controllers.h"

extern const char* const deviceId;   // DEVICE_ID from secrets.h; also the MQTT username

void networkBegin();       // setup(): start Wi-Fi and set up the MQTT client (does not wait)
void networkService();     // loop(): queued events out, Wi-Fi and MQTT upkeep, controller check
void publishHeartbeat();   // loop(), every HEARTBEAT_MS

// Wi-Fi and broker settings. Defaults come from secrets.h; the console's SET
// command saves new ones in flash and reconnects, and FORGET goes back to the
// defaults. Used from loop() only (the console runs there).
struct NetSettings {
  char ssid[33];     // Wi-Fi name (case-sensitive, 2.4 GHz network)
  char pass[65];     // Wi-Fi password, empty for an open network
  char broker[64];   // the Pi's IP address (or a DNS name)
};
NetSettings netSettings(bool* fromFlash = nullptr);
const char* netSet(const char* what, const char* value);   // what = WIFI, PASS or BROKER; nullptr = OK, else why not
void        netForget();

// For the OLED and the console.
struct NetStatus {
  bool        wifi, mqtt;
  CtrlCounts  ctrl;          // controllers that depend on this device, by state
  int         queuedEvents;  // waiting to be sent
  uint32_t    droppedEvents; // lost because the queue overflowed while offline
};
NetStatus networkStatus();
