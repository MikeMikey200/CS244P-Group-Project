#pragma once
// =============================================================================
//  The only data the two tasks share (see main.cpp). The safety task and loop()
//  never touch each other's variables: they hand data over through the
//  functions below, which copy it under one lock, or through atomic flags.
//  So a slow or blocked network call in loop() can never delay a trip.
// =============================================================================
#include <atomic>
#include "types.h"
#include "settings.h"

void sharedBegin();          // setup(): call before anything calls pushEvent()

// Safety task -> everyone else: state and live readings, every 5 ms.
void     writeSnapshot(const Snapshot& s);
Snapshot readSnapshot(bool resetPeaks);    // true = the heartbeat starts a new peak / max-cycle period

// loop() -> safety task: the trip limits (from flash at boot, then from the Pi).
void   writeLimits(const Limits& L);
Limits readLimits();

// Safety task -> loop(): a new upright reference after CAL, for loop() to save to flash.
void shareNewUpright(const Vec3& ref);
bool takeNewUpright(Vec3& ref);            // true once for each new reference

// Either task -> loop(): events to print and send. Never blocks; if the queue is full the event is dropped.
void pushEvent(EvType type, Cause cause = Cause::NONE, float value = NAN, float limit = NAN,
               const char* detail = "", uint32_t ackMs = 0);
bool popEvent(Event& e);

// Single flags
extern std::atomic<bool>     reqCalibrate;     // console -> safety task: CAL
extern std::atomic<bool>     reqTripConsole;   // console -> safety task: TRIP
extern std::atomic<bool>     ctrlLinkOk;       // network -> safety task: controllers checked in, none lost
extern std::atomic<uint32_t> safetyCycles;     // safety task -> loop(): +1 every cycle (stall check)
