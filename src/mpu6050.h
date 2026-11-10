#pragma once
// =============================================================================
//  MPU-6050 accelerometer + gyro, driven directly through its I2C registers.
//  Set up for +/-8 g, +/-500 deg/s, a ~94 Hz low-pass filter and 200 samples/s.
// =============================================================================
#include <Arduino.h>
#include "types.h"

constexpr uint8_t MPU_SAMPLE_BYTES = 14;   // accel XYZ, temp, gyro XYZ (big-endian, signed)

// Wake the chip and set ranges/filters. Also used to recover a sensor that reset.
// Returns false if any write failed or didn't stick. whoOut gets the WHO_AM_I byte.
bool mpuConfigure(uint8_t* whoOut = nullptr);

// Read one sample (MPU_SAMPLE_BYTES bytes) into raw. Returns false if the read failed.
bool mpuReadSample(uint8_t* raw);

// Convert a raw sample to acceleration in g and rotation in deg/s.
void decodeRaw(const uint8_t* raw, Vec3& accG, Vec3& gyroDps);
