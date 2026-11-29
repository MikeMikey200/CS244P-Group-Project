#pragma once

// setup(), first thing: LEDs, buzzer and buttons, straight into the
// tripped state.
void safetyBeginOutputs();

void safetyBeginSensors();

// The FreeRTOS task body. setup() starts it.
void safetyTask(void*);
