#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include "iot_common.h"
#include "config.h"
#include "types.h"
#include "shared.h"
#include "safety.h"
#include "network.h"
#include "oled.h"

void setup() {
  iotStartSerial("Smart Equipment Safety Interlock");
  safetyBeginOutputs();   // straight into the tripped state

  iotInitI2C();
  Wire.setClock(400000);
  Wire.setTimeOut(10);    // ms; a stuck bus must not stall the safety loop for long
  iotInitSPI();
  oledBegin();

  sharedBegin();
  safetyBeginSensors();
  pushEvent(EvType::BOOT, Cause::BOOT);
  networkBegin();         // doesn't wait; safety never depends on the network

  // Hardware watchdog on both tasks: a hang reboots into the tripped state.
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  xTaskCreatePinnedToCore(safetyTask, "safety", 6144, nullptr, 3, nullptr, 1);
  enableLoopWDT();
  Serial.println("Starting TRIPPED. Press ACK when the device is upright and still. Type CAL to set upright.");
}

// Serial console: CAL takes the current orientation as upright.
static void consolePoll() {
  static String lineBuffer;
  while (Serial.available()) {
    const char received = Serial.read();
    if (received != '\n') { if (received != '\r' && lineBuffer.length() < 20) lineBuffer += received; continue; }
    lineBuffer.trim();
    if (lineBuffer.equalsIgnoreCase("CAL")) calibrateRequested = true;
    lineBuffer = "";
  }
}

void loop() {
  static uint32_t lastHeartbeatMs = 0, lastDrawMs = 0;
  consolePoll();
  networkService();
  if (iotEvery(HEARTBEAT_MS, lastHeartbeatMs)) publishHeartbeat();
  if (iotEvery(DISPLAY_MS, lastDrawMs)) oledDraw();
  saveUprightIfNew();
  delay(2);
}
