#pragma once
// The only data the safety task and loop() share, so a slow network call can never delay a trip.
#include <atomic>
#include "types.h"

void sharedBegin();

void     writeSnapshot(const Snapshot& snapshot);   // safety task, every cycle
Snapshot readSnapshot(bool resetPeak);              // true = a heartbeat collects the impact peak

// Never blocks; if the queue is full the event is dropped.
void pushEvent(EvType type, Cause cause = Cause::NONE, float value = NAN, float limit = NAN,
               const char* detail = "", uint32_t ackMs = 0);
bool popEvent(Event& event);

// The upright reference in flash. The safety task hands a new one (from CAL) to loop() to save.
bool loadUpright(Vec3& reference);
void saveUpright(const Vec3& reference);
void shareNewUpright(const Vec3& reference);
void saveUprightIfNew();

extern std::atomic<bool> calibrateRequested;   // console -> safety task
extern std::atomic<bool> brokerConnected;      // network -> safety task (yellow LED)
