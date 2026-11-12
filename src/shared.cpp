// =============================================================================
//  Hand-over between the safety task and loop() (see shared.h). The Snapshot,
//  limits and upright reference are copied under one spinlock, held only for
//  the copy, so neither task ever sees a half-written value. Events go
//  through a FreeRTOS queue that never blocks.
// =============================================================================
#include "shared.h"

// Events the safety task can queue before loop() picks them up
constexpr int EVENT_QUEUE_LEN = 24;

static portMUX_TYPE shareMux = portMUX_INITIALIZER_UNLOCKED;   // guards the three variables below
static Snapshot shared;                // safety task -> loop
static Limits   sharedLimits;          // loop -> safety task
static Vec3     sharedRef{0, 0, 1};    // safety task -> loop (to save after CAL)
static std::atomic<bool> refDirty{false};
static QueueHandle_t eventQueue = nullptr;

std::atomic<bool>     reqCalibrate{false}, reqTripConsole{false}, ctrlLinkOk{false};
std::atomic<uint32_t> safetyCycles{0};

void sharedBegin() { eventQueue = xQueueCreate(EVENT_QUEUE_LEN, sizeof(Event)); }

// Safety task, every cycle
void writeSnapshot(const Snapshot& s) {
  portENTER_CRITICAL(&shareMux);
  // Peaks keep their maximum until a heartbeat collects them with readSnapshot(true).
  const float    peak    = shared.peakDynG   > s.peakDynG   ? shared.peakDynG   : s.peakDynG;
  const uint32_t slowest = shared.maxCycleUs > s.maxCycleUs ? shared.maxCycleUs : s.maxCycleUs;
  shared = s;
  shared.peakDynG   = peak;
  shared.maxCycleUs = slowest;
  portEXIT_CRITICAL(&shareMux);
}

// loop(): the latest snapshot
Snapshot readSnapshot(bool resetPeaks) {
  portENTER_CRITICAL(&shareMux);
  Snapshot s = shared;
  if (resetPeaks) { shared.peakDynG = 0; shared.maxCycleUs = 0; }
  portEXIT_CRITICAL(&shareMux);
  return s;
}

void writeLimits(const Limits& L) {
  portENTER_CRITICAL(&shareMux);
  sharedLimits = L;
  portEXIT_CRITICAL(&shareMux);
}

Limits readLimits() {
  portENTER_CRITICAL(&shareMux);
  Limits L = sharedLimits;
  portEXIT_CRITICAL(&shareMux);
  return L;
}

void shareNewUpright(const Vec3& ref) {
  portENTER_CRITICAL(&shareMux);
  sharedRef = ref;
  portEXIT_CRITICAL(&shareMux);
  refDirty = true;
}

bool takeNewUpright(Vec3& ref) {
  if (!refDirty.exchange(false)) return false;
  portENTER_CRITICAL(&shareMux);
  ref = sharedRef;
  portEXIT_CRITICAL(&shareMux);
  return true;
}

// Queue an event for loop() to print and send. Never waits: if the queue is
// full the event is dropped (the trip itself has already happened).
void pushEvent(EvType type, Cause cause, float value, float limit, const char* detail, uint32_t ackMs) {
  Event e{};
  e.type = type; e.cause = cause; e.value = value; e.limit = limit;
  e.atMs = millis(); e.ackMs = ackMs;
  strlcpy(e.detail, detail ? detail : "", sizeof e.detail);
  if (eventQueue) xQueueSend(eventQueue, &e, 0);  // never block the safety task
}

bool popEvent(Event& e) { return eventQueue && xQueueReceive(eventQueue, &e, 0) == pdTRUE; }
