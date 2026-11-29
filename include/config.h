#pragma once
#include <Arduino.h>
#include "iot_pins.h"

constexpr uint8_t LED_RED    = IoTPins::LED_1;
constexpr uint8_t LED_YELLOW = IoTPins::LED_2;
constexpr uint8_t LED_GREEN  = IoTPins::LED_3;
constexpr uint8_t BTN_ACK    = IoTPins::BUTTON_1;
constexpr uint8_t BTN_ESTOP  = IoTPins::BUTTON_2;

// Trip limits
constexpr float    TILT_LIMIT_DEG   = 25.0f;  // trip when tilt from upright exceeds this...
constexpr uint32_t TILT_HOLD_MS     = 1000;   // ...for this long
constexpr float    VIB_LIMIT_G      = 0.5f;   // trip when 1 s vibration RMS exceeds this...
constexpr uint16_t VIB_WINDOWS      = 3;      // ...for this many windows in a row
constexpr float    IMPACT_LIMIT_G   = 2.5f;   // trip when acceleration minus gravity exceeds this...
constexpr uint16_t IMPACT_SAMPLES   = 2;      // ...for this many samples in a row
constexpr float    WARN_FRACTION    = 0.7f;   // warn above this fraction of any limit

constexpr uint32_t SAMPLE_PERIOD_MS       = 5;      // 200 Hz sensor loop
constexpr uint16_t VIB_WINDOW_SAMPLES     = 200;    // 1 s vibration windows
constexpr float    FILTER_ALPHA           = 0.98f;  // complementary filter: weight on the gyro
constexpr float    ACCEL_TRUST_MIN_G      = 0.85f;  // accelerometer only corrects tilt near 1 g
constexpr float    ACCEL_TRUST_MAX_G      = 1.15f;
constexpr uint16_t SENSOR_MAX_FAILS       = 20;     // failed reads in a row = sensor fault
constexpr uint16_t SENSOR_FROZEN_SAMPLES  = 200;    // identical samples in a row = frozen sensor
constexpr uint16_t SENSOR_RECOVER_SAMPLES = 200;    // good samples before it counts as healthy again
constexpr uint32_t ACK_STABLE_MS          = 2000;   // conditions must be normal this long before ACK works
constexpr float    ACK_TILT_FRACTION      = 0.9f;   // and tilt back under 90% of its limit
constexpr uint32_t WARN_HOLD_MS           = 2000;
constexpr uint32_t WARN_EVENT_GAP_MS      = 30000;  // at most one WARNING event per 30 s
constexpr uint8_t  DEBOUNCE_SAMPLES       = 4;      // 20 ms button debounce
constexpr uint16_t ALARM_HZ               = 2700;
constexpr uint32_t WDT_TIMEOUT_S          = 20;     // hardware watchdog; longer than a worst-case MQTT connect

constexpr char     TLS_SERVER_NAME[]       = "safety-broker";  // name in the broker's certificate
constexpr uint32_t TLS_CONNECT_TIMEOUT_S   = 3;
constexpr uint32_t TLS_HANDSHAKE_TIMEOUT_S = 5;
constexpr uint32_t MQTT_SOCKET_TIMEOUT_S   = 3;
constexpr uint32_t MQTT_RETRY_MS           = 5000;
constexpr uint32_t HEARTBEAT_MS            = 1000;
constexpr uint32_t DISPLAY_MS              = 200;
