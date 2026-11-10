#pragma once
// =============================================================================
//  The safety task: sensor, trip detection, buttons, LEDs, buzzer, servo.
//  Runs every 5 ms at high priority and never touches the network, so losing
//  Wi-Fi or the Pi never disables protection.
// =============================================================================

// setup(), first thing: LEDs, servo, buzzer and buttons, straight into the
// locked-out state.
void safetyBeginOutputs();

// setup(), after I2C, the OLED and settingsBegin(): BMP280, MPU-6050, boot
// calibration (keep the device still for 1 s) and the upright reference.
// The device starts TRIPPED with cause BOOT.
void safetyBeginSensors();

// The FreeRTOS task body. setup() starts it.
void safetyTask(void*);
