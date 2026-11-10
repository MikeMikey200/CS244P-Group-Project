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

// For the OLED and the console.
struct NetStatus {
  bool        wifi, mqtt;
  CtrlCounts  ctrl;          // controllers that depend on this device, by state
  int         queuedEvents;  // waiting to be sent
  uint32_t    droppedEvents; // lost because the queue overflowed while offline
};
NetStatus networkStatus();
