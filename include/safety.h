#pragma once
#ifndef SAFETY_H
#define SAFETY_H

#include <Arduino.h>

enum SafetyState { NORMAL, WARNING, TRIPPED };
struct AccelG { float x, y, z; };

// need to match JSON field from iot/<id>/config topic
struct SafetyConfig {
  float tiltLimitDegree = 25.0f;  // maximum possible degree of tilt before the safety system trips
  uint32_t tiltHoldMs = 1000;     // duration in milliseconds the tilt must be held before the safety system trips, to prevent false positives
  float vibrationLimitG = 0.5f;   // maximum vibration level in g before the safety system trips
  int vibrationWindows = 3;       // duration in milliseconds used to evaluate vibration levels
  float impactLimitG = 2.5f;      // maximum impact level in g before the safety system trips
  int impactSamples = 2;          // number of samples used to evaluate impact levels
  float warnFraction = 0.7f;      // fraction of the trip limit at which the safety system enters a warning state
};

// snapshot of live metrics for 1s heartbeats
struct TelemetrySnapshot {
  SafetyState state;
  SafetyConfig config;            
  String cause;                   // reason for fault if tripped
  AccelG accel;                   // current acceleration in g
  float tiltDegree;               // current tilt angle in degrees
  float vibRms;                   // current vibration RMS level in g
  float peakG;                    // current peak acceleration in g
  int servoAngle;                 // current servo angle in degrees
  uint32_t trips;                 // total number of trips since boot
  uint32_t maxLoopUs;             // the longest execution time in us to prove that the safety loop never misses the real time
  bool sensorOk;                  // whether the sensor MPU-6050 is functioning correctly
};

// event payload queued by the safety task for MQTT to publish to iot/<id>/events topic
struct SafetyEvent {
  bool pending = false;           // a flag indicate whether a new event is waiting
  String eventType;               // type of the safety event "TRIP", "WARNING", "ACK", "ACK_REJECTED",
                                  // "SENSOR_RECOVERED", "CALIBRATED", "CONFIG", or "CONFIG_REJECTED" this is the part of the proposal schema not sure how to use this yet
  String cause;                   // reason for the safety event "TILT", "VIBRATION", "IMPACT"
  float value;                    // current value that triggered the safety event
  float limit;                    // threshold that triggered the safety event
  uint32_t timestampMs;           // timestamp in milliseconds when the safety event occurred
};

void initSafety();
void startSafetyTask();
TelemetrySnapshot getTelemetrySnapshot(bool resetIntervalStats = false);
SafetyEvent consumePendingEvent();
bool updateSafetyConfig(const SafetyConfig& newCfg);
void setServoAngleManual(int angle);
const char* safetyStateToString(SafetyState s);

#endif // SAFETY_H