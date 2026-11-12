// =============================================================================
//  MPU-6050 driver (see mpu6050.h). Uses the chip's registers over I2C
//  directly instead of a library, so every setting is visible here and every
//  failed read is reported: the safety task trips on repeated failures.
// =============================================================================
#include <Wire.h>
#include "mpu6050.h"
#include "iot_pins.h"

// Registers
constexpr uint8_t MPU_SMPLRT_DIV   = 0x19;
constexpr uint8_t MPU_CONFIG       = 0x1A;
constexpr uint8_t MPU_GYRO_CONFIG  = 0x1B;
constexpr uint8_t MPU_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;  // first of the 14 sample bytes
constexpr uint8_t MPU_PWR_MGMT_1   = 0x6B;
constexpr uint8_t MPU_WHO_AM_I     = 0x75;
constexpr uint8_t ACCEL_CFG_8G     = 0x10;  // +/-8 g so hard impacts don't clip
constexpr float   ACCEL_LSB_PER_G  = 4096.0f;
constexpr uint8_t GYRO_CFG_500DPS  = 0x08;  // +/-500 deg/s
constexpr float   GYRO_LSB_PER_DPS = 65.5f;

// Write one register
static bool mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;   // 0 = the chip ACKed every byte
}

// Read `len` consecutive registers starting at `reg` into buf. Returns true on success.
static bool mpuReadRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start, keep the bus
  if (Wire.requestFrom(IoTPins::MPU6050_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// Wake the chip and set rate, filter and ranges, then read the accelerometer
// range back to prove the writes landed (see mpu6050.h).
bool mpuConfigure(uint8_t* whoOut) {
  bool ok = mpuWriteReg(MPU_PWR_MGMT_1, 0x01)            // wake up, clock from X gyro PLL
         && mpuWriteReg(MPU_SMPLRT_DIV, 4)               // 1 kHz / (1 + 4) = 200 Hz
         && mpuWriteReg(MPU_CONFIG, 0x02)                // low-pass ~94 Hz: keeps impact spikes
         && mpuWriteReg(MPU_GYRO_CONFIG, GYRO_CFG_500DPS)
         && mpuWriteReg(MPU_ACCEL_CONFIG, ACCEL_CFG_8G);
  uint8_t who = 0, accelCfg = 0;
  ok = ok && mpuReadRegs(MPU_WHO_AM_I, &who, 1)
          && mpuReadRegs(MPU_ACCEL_CONFIG, &accelCfg, 1)
          && accelCfg == ACCEL_CFG_8G;                   // proves the writes really landed
  if (whoOut) *whoOut = who;
  return ok;
}

// All 14 sample bytes in one read, so every value comes from the same instant
bool mpuReadSample(uint8_t* raw) { return mpuReadRegs(MPU_ACCEL_XOUT_H, raw, MPU_SAMPLE_BYTES); }

// Each value is a signed 16-bit big-endian number. Dividing by the scale for
// the chosen range gives g (accelerometer) or deg/s (gyro).
void decodeRaw(const uint8_t* raw, Vec3& accG, Vec3& gyroDps) {
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = (int16_t)((raw[2 * i] << 8) | raw[2 * i + 1]);
  accG    = {r[0] / ACCEL_LSB_PER_G, r[1] / ACCEL_LSB_PER_G, r[2] / ACCEL_LSB_PER_G};
  gyroDps = {r[4] / GYRO_LSB_PER_DPS, r[5] / GYRO_LSB_PER_DPS, r[6] / GYRO_LSB_PER_DPS};  // r[3] = die temp
}
