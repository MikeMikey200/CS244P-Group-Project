#pragma once
#include <Arduino.h>

extern const char* const deviceId;   // DEVICE_ID from secrets.h; also the MQTT username

void networkBegin();       // setup(): start Wi-Fi and set up the MQTT client (does not wait)
void networkService();     // loop(): send events, keep MQTT connected
void publishHeartbeat();   // loop(), every HEARTBEAT_MS
bool wifiConnected();
bool mqttConnected();
