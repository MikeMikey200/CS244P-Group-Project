#pragma once
// =============================================================================
//  Firmware version, pins, and every timing / tuning constant, in one place.
//  Passwords and network addresses are NOT here: they are in include/secrets.h
//  (not committed), which only network.cpp includes.
// =============================================================================
#include <Arduino.h>
#include "iot_pins.h"

constexpr char FW_VERSION[] = "1.2.0";

// ================================ KIT WIRING =================================
//   MPU-6050 on I2C (SDA 21, SCL 22, 0x68)   BMP280 on I2C (0x76), optional
//   Red LED 2, Yellow LED 4, Green LED 15    Passive buzzer 27
//   Button 1 (GPIO 32) = ACK / reset         Button 2 (GPIO 33) = manual E-stop
//   Servo 13 = lockout arm                   SPI OLED (CS 5, DC 16, RST 17)
// The pin numbers come from the kit's pin map, include/iot_pins.h.
constexpr uint8_t LED_RED    = IoTPins::LED_1;
constexpr uint8_t LED_YELLOW = IoTPins::LED_2;
constexpr uint8_t LED_GREEN  = IoTPins::LED_3;
constexpr uint8_t BTN_ACK    = IoTPins::BUTTON_1;
constexpr uint8_t BTN_ESTOP  = IoTPins::BUTTON_2;

// Lockout arm positions (degrees)
constexpr int SERVO_RUN_DEG     = 90;
constexpr int SERVO_LOCKOUT_DEG = 0;

// ================================ SAFETY TASK ================================
constexpr uint32_t SAMPLE_PERIOD_MS       = 5;      // 200 Hz sensor loop
constexpr uint16_t VIB_WINDOW_SAMPLES     = 200;    // 1-second vibration windows
constexpr float    FILTER_ALPHA           = 0.98f;  // complementary filter: weight on the gyro
constexpr float    ACCEL_TRUST_MIN_G      = 0.85f;  // only let the accelerometer correct tilt
constexpr float    ACCEL_TRUST_MAX_G      = 1.15f;  //   when |a| is close to 1 g (not a jolt)
constexpr uint16_t SENSOR_MAX_FAILS       = 20;     // 20 failed reads in a row (100 ms) = sensor fault
constexpr uint16_t SENSOR_FROZEN_SAMPLES  = 200;    // 1 s of bit-identical data = frozen sensor
constexpr uint16_t SENSOR_RECOVER_SAMPLES = 200;    // 1 s of good data before it counts as healthy again
constexpr uint32_t ACK_STABLE_MS          = 2000;   // conditions must be normal this long before ACK works
constexpr float    ACK_TILT_FRACTION      = 0.9f;   // and tilt back under 90% of its limit (hysteresis)
constexpr uint32_t WARN_HOLD_MS           = 2000;   // warning stays on 2 s after the last near-limit reading
constexpr uint32_t WARN_EVENT_GAP_MS      = 30000;  // at most one WARNING event per 30 s
constexpr uint8_t  DEBOUNCE_SAMPLES       = 4;      // 4 x 5 ms = 20 ms button debounce
constexpr uint16_t ALARM_HZ               = 2700;   // buzzer tone while tripped

// ================================= WATCHDOGS =================================
constexpr uint32_t WDT_TIMEOUT_S          = 20;     // hardware task watchdog; > worst-case MQTT connect below
constexpr uint32_t SAFETY_STALL_MS        = 500;    // loop() reboots if the safety task stops this long

// ================================== NETWORK ==================================
// The name in the broker's TLS certificate (TLS_NAME in pi/setup.sh). We connect
// to MQTT_BROKER's IP but verify this name, so the certificate stays valid if
// the Pi's IP address changes.
constexpr char     TLS_SERVER_NAME[]       = "safety-broker";
constexpr uint32_t TLS_CONNECT_TIMEOUT_S   = 3;     // TCP connect
constexpr uint32_t TLS_HANDSHAKE_TIMEOUT_S = 5;     // TLS handshake (~1-2 s normally on an ESP32)
constexpr uint32_t MQTT_SOCKET_TIMEOUT_S   = 3;     // waiting for the broker's CONNACK
constexpr uint32_t HEARTBEAT_MS            = 1000;
constexpr uint32_t CTRL_TIMEOUT_MS         = 3000;  // a controller counts as lost after 3 s without a check-in
constexpr int      MAX_CONTROLLERS         = 8;     // controllers this ESP32 keeps track of
constexpr uint32_t MQTT_RETRY_MS           = 5000;
constexpr uint32_t WIFI_RETRY_MS           = 30000;

// ================================== DISPLAY ==================================
constexpr uint32_t DISPLAY_MS             = 200;    // redraw the OLED 5 times a second
constexpr uint32_t REJECT_SHOW_MS         = 3000;   // how long the OLED shows "NOT SAFE" after a refused ACK
