#pragma once
#include <Arduino.h>
#include "types.h"

constexpr uint8_t MPU_SAMPLE_BYTES = 14;   // accel XYZ, temp, gyro XYZ (big-endian, signed)

// Wake the chip and set ranges/filters. Also used to recover a sensor that reset.
// Returns false if any write failed or didn't stick.
bool mpuConfigure();

// Read one sample (MPU_SAMPLE_BYTES bytes) into raw. Returns false if the read failed.
bool mpuReadSample(uint8_t* raw);

// Convert a raw sample to acceleration in g and rotation in deg/s.
void decodeRaw(const uint8_t* raw, Vec3& accG, Vec3& gyroDps);
