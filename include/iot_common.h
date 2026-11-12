#pragma once
// =============================================================================
//  IoT@UCI kit helpers (course starter code): serial banner, I2C and SPI
//  start-up on the kit's pins, a non-blocking timer, and an I2C bus scan.
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "iot_pins.h"

// Serial at 115200 baud and a banner with the activity name
inline void iotStartSerial(const char* activityName) {
  Serial.begin(115200);
  delay(600);
  Serial.println();
  Serial.println("========================================");
  Serial.print("IoT@UCI Activity: ");
  Serial.println(activityName);
  Serial.println("========================================");
}

// I2C bus on the kit's pins (MPU-6050, BMP280)
inline void iotInitI2C() {
  Wire.begin(IoTPins::I2C_SDA, IoTPins::I2C_SCL);
}

// SPI bus on the kit's pins (OLED)
inline void iotInitSPI() {
  SPI.begin(IoTPins::SPI_SCK, IoTPins::SPI_MISO, IoTPins::SPI_MOSI);
}

// Print the chip's unique id (from its factory MAC address)
inline void iotPrintDeviceId() {
  uint64_t chipid = ESP.getEfuseMac();
  Serial.print("ESP32 chip id: 0x");
  Serial.println((uint32_t)(chipid & 0xFFFFFFFF), HEX);
}

// True once every intervalMs, without blocking. Usage:
//   static uint32_t last = 0;  if (iotEvery(1000, last)) { ... }
inline bool iotEvery(uint32_t intervalMs, uint32_t& lastMs) {
  const uint32_t now = millis();
  if (now - lastMs >= intervalMs) {
    lastMs = now;
    return true;
  }
  return false;
}

// Print the address of every device that answers on the I2C bus
inline void iotI2CScan() {
  Serial.println("Scanning I2C bus...");
  int count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found I2C device at 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      count++;
    }
  }
  Serial.print("I2C devices found: ");
  Serial.println(count);
}
