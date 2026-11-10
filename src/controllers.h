#pragma once
// =============================================================================
//  The controllers: machines running controller/safety_controller.py that have
//  checked in and said they depend on this ESP32. Each one checks in every
//  second on ctrl/<name>/heartbeat (RUN or PAUSED) and reports ONLINE,
//  SHUTDOWN, STOPPED or OFFLINE on ctrl/<name>/status.
//
//  A TRIP event from this ESP32 is their order to shut down. Each one answers
//  with SHUTDOWN once it has stopped, so the OLED and the console can show
//  which machines have confirmed.
//
//  This list is only for showing who is protected (OLED, console, heartbeat,
//  yellow LED). Nothing a controller sends can change the safety state.
//  Used from loop() only: MQTT callbacks run inside loop().
// =============================================================================
#include <Arduino.h>
#include <ArduinoJson.h>

enum class CtrlState : uint8_t {
  RUN,        // checking in, its job is running
  PAUSED,     // checking in, its job is paused (lost contact, or waiting for ACK)
  SHUTDOWN,   // confirmed it shut down after a trip, and exited
  LOST,       // stopped checking in without saying why
};
const char* ctrlStateName(CtrlState s);

struct CtrlInfo {
  char      name[24];
  CtrlState state;
  uint32_t  lastMs;    // millis() of its last message
};

struct CtrlCounts {
  int run = 0, paused = 0, off = 0, lost = 0;
  int connected() const { return run + paused; }
  int known() const     { return run + paused + off + lost; }
};

// network.cpp hands over every message on ctrl/<name>/heartbeat and ctrl/<name>/status.
void controllersOnMessage(const char* name, bool isStatus, JsonDocument& doc);

void       controllersSweep();                      // loop(): silent for CTRL_TIMEOUT_MS -> LOST
CtrlCounts controllersCount();
int        controllersList(CtrlInfo* out, int max);  // copies up to max entries; returns how many
