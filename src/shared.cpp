#include <Preferences.h>
#include "shared.h"

static portMUX_TYPE shareLock = portMUX_INITIALIZER_UNLOCKED;
static Snapshot sharedSnapshot;
static Vec3     sharedUprightRef{0, 0, 1};
static std::atomic<bool> newUprightPending{false};
static QueueHandle_t eventQueue = nullptr;
static Preferences preferences;

std::atomic<bool> calibrateRequested{false}, brokerConnected{false};

void sharedBegin() {
  eventQueue = xQueueCreate(16, sizeof(Event));
  preferences.begin("safety", false);
}

// The impact peak keeps its maximum until a heartbeat collects it.
void writeSnapshot(const Snapshot& snapshot) {
  portENTER_CRITICAL(&shareLock);
  const float highestPeak = max(sharedSnapshot.peakDynamicG, snapshot.peakDynamicG);
  sharedSnapshot = snapshot;
  sharedSnapshot.peakDynamicG = highestPeak;
  portEXIT_CRITICAL(&shareLock);
}

Snapshot readSnapshot(bool resetPeak) {
  portENTER_CRITICAL(&shareLock);
  Snapshot snapshot = sharedSnapshot;
  if (resetPeak) sharedSnapshot.peakDynamicG = 0;
  portEXIT_CRITICAL(&shareLock);
  return snapshot;
}

void pushEvent(EvType type, Cause cause, float value, float limit, const char* detail, uint32_t ackMs) {
  Event event{type, cause, value, limit, ackMs, ""};
  strlcpy(event.detail, detail, sizeof event.detail);
  xQueueSend(eventQueue, &event, 0);
}

bool popEvent(Event& event) { return xQueueReceive(eventQueue, &event, 0) == pdTRUE; }

bool loadUpright(Vec3& reference) {
  Vec3 saved;
  if (preferences.getBytes("ref", &saved, sizeof saved) != sizeof saved) return false;
  reference = saved;
  return true;
}

void saveUpright(const Vec3& reference) { preferences.putBytes("ref", &reference, sizeof reference); }

void shareNewUpright(const Vec3& reference) {
  portENTER_CRITICAL(&shareLock);
  sharedUprightRef = reference;
  portEXIT_CRITICAL(&shareLock);
  newUprightPending = true;
}

// loop(): flash writes take milliseconds, so the safety task never does them.
void saveUprightIfNew() {
  if (!newUprightPending.exchange(false)) return;
  portENTER_CRITICAL(&shareLock);
  const Vec3 reference = sharedUprightRef;
  portEXIT_CRITICAL(&shareLock);
  saveUpright(reference);
}
