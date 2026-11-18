// =============================================================================
//  Smart Equipment Safety Interlock - ESP32 firmware
//  CS244P Fall 2026, Group 13
//
//  What it does (from the project proposal):
//    * Reads the MPU-6050 200 times per second and computes
//        - tilt away from upright  (complementary filter: gyro + accelerometer,
//                                   so brief jolts don't look like tilt)
//        - vibration strength      (RMS acceleration over 1-second windows)
//        - impacts                 (spikes of acceleration with gravity removed)
//    * TRIPS when a limit is exceeded for its minimum duration:
//        buzzer on, red LED flashing, cause on the OLED, and a TRIP event (the shutdown command) sent over MQTT.
//    * Any number of machines run controller/safety_controller.py and check
//      in with this ESP32 every second. The TRIP reaches all of them at once;
//      each one stops its job, reports SHUTDOWN back, and exits. The OLED and
//      STATUS show who has confirmed (controllers.h).
//    * Stays tripped until conditions are back to normal AND the operator
//      presses the ACK button on the device. There is no remote reset.
//    * Fails safe: boots tripped, trips if the sensor stops answering or
//      freezes, a watchdog reboots hung firmware (into the tripped state),
//      and every safety decision is made locally, so losing Wi-Fi or the Pi
//      never disables protection.
//
//  What the LEDs mean (only one is on at a time, the most important):
//    Red flashing         TRIPPED, equipment locked out, not safe to reset yet
//    Red steady           TRIPPED, conditions are OK now: press ACK
//    Yellow steady        early warning (a reading is near its limit)
//    Yellow slow blink    no controller has checked in, or one stopped
//                         checking in without saying it shut down
//    Green steady         normal
//
//  Two FreeRTOS tasks:
//    safetyTask (priority 3, every 5 ms): sensor, detection, buttons, LEDs,
//                                         buzzer. Never touches the network.
//    loop()     (priority 1)            : Wi-Fi, MQTT, OLED, serial console, flash.
//  They share data only through shared.h, so a slow or blocked network call
//  can never delay a trip.
//
//  Files (each .h says what its module does; the .cpp has the details):
//    main.cpp      setup(), loop() and the watchdogs (this file)
//    config.h      firmware version, pins, every timing and tuning constant
//    types.h       states, trip causes, events, vectors, the shared Snapshot
//    settings.*    trip limits and their allowed ranges; saving them and the
//                  upright reference to flash
//    shared.*      the only data the two tasks share
//    mpu6050.*     MPU-6050 driver (I2C registers)
//    safety.*      the safety task
//    network.*     Wi-Fi, MQTT over TLS, heartbeats, events, limits from the hub
//    controllers.* the machines that checked in and depend on this device
//    oled.*        status screen
//    console.*     serial commands
//  Passwords and addresses are in include/secrets.h (not committed), which
//  only network.cpp includes.
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include "iot_common.h"
#include "config.h"
#include "types.h"
#include "settings.h"
#include "shared.h"
#include "safety.h"
#include "network.h"
#include "oled.h"
#include "console.h"

// Why the chip last restarted. Sent with the BOOT event, so the Pi's log shows
// crashes, brownouts and watchdog resets.
static const char* resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "POWER_ON";
    case ESP_RST_EXT:      return "RESET_PIN";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "CRASH";
    case ESP_RST_INT_WDT:  return "INT_WATCHDOG";
    case ESP_RST_TASK_WDT: return "TASK_WATCHDOG";
    case ESP_RST_WDT:      return "WATCHDOG";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "OTHER";
  }
}

// ================================== SETUP ====================================
void setup() {
  iotStartSerial("Smart Equipment Safety Interlock");
  Serial.printf("Device id: %s  firmware %s  reset reason: %s\n", deviceId, FW_VERSION, resetReasonName());

  // Outputs first, straight into the tripped (locked out) state.
  safetyBeginOutputs();

  iotInitI2C();
  Wire.setClock(400000);
  Wire.setTimeOut(10);   // ms; a stuck bus must not stall the safety loop for long
  iotInitSPI();
  oledBegin();

  sharedBegin();
  settingsBegin();       // limits from flash, or the defaults
  safetyBeginSensors();  // sensors, 1-s boot calibration, upright reference
  pushEvent(EvType::BOOT, Cause::BOOT, NAN, NAN, resetReasonName());

  // Network: everything non-blocking. Safety never waits for it.
  networkBegin();

  // Hardware task watchdog: if either task stops checking in for WDT_TIMEOUT_S,
  // the chip reboots, which lands back in the tripped state.
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  xTaskCreatePinnedToCore(safetyTask, "safety", 6144, nullptr, 3, nullptr, 1);
  enableLoopWDT();

  consolePrintHelp();
  Serial.println("Starting TRIPPED (boot). Press ACK when the device is upright and still.");
}

// =================================== LOOP ====================================
// Software watchdog on the safety task, much tighter than the hardware one:
// reboot if its cycle counter stops moving for SAFETY_STALL_MS.
static void checkSafetyTaskAlive() {
  static uint32_t lastCycles = 0;
  static uint32_t cyclesChangedMs = millis();   // start the stall timer at the first loop()
  const uint32_t now = millis();
  const uint32_t cycles = safetyCycles.load();
  if (cycles != lastCycles) {
    lastCycles = cycles;
    cyclesChangedMs = now;
  } else if (now - cyclesChangedMs > SAFETY_STALL_MS) {
    Serial.println("FATAL: safety task stalled, rebooting");
    Serial.flush();
    ESP.restart();
  }
}

// Network, display and console. The safety task runs on its own and preempts this.
void loop() {
  static uint32_t lastHb = 0, lastDraw = 0;

  consolePoll();
  networkService();
  if (iotEvery(HEARTBEAT_MS, lastHb)) publishHeartbeat();
  if (iotEvery(DISPLAY_MS, lastDraw)) oledDraw();
  saveUprightIfNew();
  checkSafetyTaskAlive();

  delay(2);
}
