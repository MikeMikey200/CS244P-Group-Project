// =============================================================================
//  MQTT topics (<id> = DEVICE_ID, <name> = a controller's name):
//    iot/<id>/heartbeat     ESP32 -> hub, controllers  every 1 s: state + live readings
//    iot/<id>/event         ESP32 -> hub, controllers  BOOT, TRIP (= shut down), ACK, ...
//    iot/<id>/status        ESP32 -> hub, controllers  "ONLINE" / "OFFLINE" (retained, last will)
//    iot/<id>/config        hub -> ESP32               limits as JSON (retained)
//    ctrl/<name>/heartbeat  controller -> ESP32s       every 1 s: RUN / PAUSED (controllers.h)
//    ctrl/<name>/status     controller -> ESP32s       ONLINE / SHUTDOWN / STOPPED / OFFLINE
//  The broker delivers each TRIP to every controller at once, however many
//  there are; this device doesn't need to send one message per controller.
//
//  MQTT runs over TLS: the ESP32 checks the Pi's certificate against the CA in
//  secrets.h before it sends its password. The broker requires that password,
//  and its ACL (pi/mosquitto/acl) only lets this device publish under iot/<id>/
//  and read its own config and the controllers' check-ins. The only thing the
//  network can change is the limits, and the device range-checks those.
// =============================================================================
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "network.h"
#include "config.h"
#include "types.h"
#include "settings.h"
#include "shared.h"
#include "controllers.h"

// WIFI_SSID, WIFI_PASSWORD, MQTT_BROKER, MQTT_PORT, DEVICE_ID, MQTT_PASSWORD, MQTT_CA_CERT.
// This is the only file that includes secrets.h.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy include/secrets.example.h to include/secrets.h and fill it in (it is gitignored)"
#endif
static_assert(sizeof(DEVICE_ID) > 1, "DEVICE_ID in secrets.h must not be empty");

const char* const deviceId = DEVICE_ID;   // also the MQTT username

static WiFiClientSecure espClient;
static PubSubClient mqttClient(espClient);

static char topicHeartbeat[64], topicEvent[64], topicStatus[64], topicConfig[64];
static const char* TOPIC_CTRL_HEARTBEATS = "ctrl/+/heartbeat";
static const char* TOPIC_CTRL_STATUSES   = "ctrl/+/status";

static uint32_t hbSeq = 0;
static uint32_t droppedEvents = 0;

// =============================== OUTGOING ====================================
// Round to 1, 2 or 3 decimals, to keep the JSON messages short
static float r1(float x) { return roundf(x * 10.0f) / 10.0f; }
static float r2(float x) { return roundf(x * 100.0f) / 100.0f; }
static float r3(float x) { return roundf(x * 1000.0f) / 1000.0f; }

// The limits in effect, added to BOOT and CONFIG events so the Pi's log shows them
static void addLimitsJson(JsonDocument& doc) {
  const Limits L = readLimits();
  JsonObject o = doc["limits"].to<JsonObject>();
  for (const auto& f : LIMIT_FIELDS) o[f.key] = r3(L.*f.member);
}

// iot/<id>/heartbeat, every second: state, readings, controller counts and
// limits. Not queued: while offline it's skipped, and the next one is 1 s away.
void publishHeartbeat() {
  const Snapshot s = readSnapshot(true);
  const Limits L = readLimits();
  JsonDocument doc;
  doc["dev"]      = deviceId;
  doc["seq"]      = ++hbSeq;
  doc["up"]       = millis();
  doc["state"]    = stateName(s.state);
  doc["cause"]    = causeName(s.cause);
  doc["tilt"]     = r2(s.tiltDeg);
  doc["vib"]      = r3(s.vibRms);
  doc["peak"]     = r2(s.peakDynG);
  doc["ready"]    = s.ready;
  doc["sensorOk"] = s.sensorOk;
  if (s.bmpOk && !isnan(s.tempC)) doc["tempC"] = r1(s.tempC);
  doc["rssi"]     = WiFi.RSSI();
  const CtrlCounts c = controllersCount();
  doc["ctrlOk"]     = ctrlLinkOk.load();
  doc["ctrlRun"]    = c.run;
  doc["ctrlPaused"] = c.paused;
  doc["ctrlOff"]    = c.off;
  doc["ctrlLost"]   = c.lost;
  doc["trips"]    = s.tripCount;
  doc["maxLoopUs"] = s.maxCycleUs;
  JsonObject lim = doc["lim"].to<JsonObject>();
  lim["tilt"]   = r2(L.tiltDeg);
  lim["vib"]    = r3(L.vibRmsG);
  lim["impact"] = r2(L.impactG);
  char buf[512];
  const size_t n = serializeJson(doc, buf, sizeof buf);
  if (mqttClient.connected()) mqttClient.publish(topicHeartbeat, (const uint8_t*)buf, n, false);
}

// Send one event on iot/<id>/event. false = not sent (it stays in the outbox).
static bool publishEvent(const Event& e) {
  JsonDocument doc;
  doc["dev"]   = deviceId;
  doc["event"] = evName(e.type);
  if (e.cause != Cause::NONE) doc["cause"] = causeName(e.cause);
  if (!isnan(e.value)) doc["value"] = r3(e.value);
  if (!isnan(e.limit)) doc["limit"] = r3(e.limit);
  if (e.type == EvType::ACK) doc["ackMs"] = e.ackMs;
  if (e.detail[0]) doc["detail"] = e.detail;
  doc["up"]    = e.atMs;
  doc["ageMs"] = millis() - e.atMs;   // lets the Pi timestamp events that waited for Wi-Fi
  if (e.type == EvType::BOOT) doc["fw"] = FW_VERSION;
  if (e.type == EvType::BOOT || e.type == EvType::CONFIG) addLimitsJson(doc);
  char buf[512];
  const size_t n = serializeJson(doc, buf, sizeof buf);
  return mqttClient.publish(topicEvent, (const uint8_t*)buf, n, false);
}

// Every event is also printed on the serial console.
static void printEvent(const Event& e) {
  Serial.printf("[EVENT] %s", evName(e.type));
  if (e.cause != Cause::NONE) Serial.printf(" cause=%s", causeName(e.cause));
  if (!isnan(e.value)) Serial.printf(" value=%.3f", e.value);
  if (!isnan(e.limit)) Serial.printf(" limit=%.3f", e.limit);
  if (e.type == EvType::ACK) Serial.printf(" ackMs=%lu", (unsigned long)e.ackMs);
  if (e.detail[0]) Serial.printf(" (%s)", e.detail);
  Serial.println();
}

// Events wait here while the network is down and go out once it is back.
constexpr int OUTBOX_SIZE = 32;
static Event outbox[OUTBOX_SIZE];
static int outHead = 0, outCount = 0;

// Move new events from the safety task's queue into the outbox, printing each one.
static void drainEvents() {
  Event e;
  while (popEvent(e)) {
    printEvent(e);
    if (outCount == OUTBOX_SIZE) {               // full: drop the oldest
      outHead = (outHead + 1) % OUTBOX_SIZE;
      outCount--;
      droppedEvents++;
    }
    outbox[(outHead + outCount) % OUTBOX_SIZE] = e;
    outCount++;
  }
}

// Send waiting events, oldest first, while connected.
static void flushOutbox() {
  while (outCount > 0 && mqttClient.connected()) {
    if (!publishEvent(outbox[outHead])) break;
    outHead = (outHead + 1) % OUTBOX_SIZE;
    outCount--;
  }
}

// =============================== INCOMING ====================================
// New limits from the hub (iot/<id>/config). Every key is range-checked, and
// one bad value rejects the whole message, so limits never end up half-applied.
static void applyConfigJson(JsonDocument& doc) {
  Limits cand = readLimits();
  for (const auto& f : LIMIT_FIELDS) {
    JsonVariantConst v = doc[f.key];
    if (v.isNull()) continue;
    float x = v.is<float>() ? v.as<float>() : NAN;
    if (f.integer) x = roundf(x);
    if (!(x >= f.lo && x <= f.hi)) {
      char msg[32];
      snprintf(msg, sizeof msg, "%s out of range", f.key);
      pushEvent(EvType::CONFIG_REJECTED, Cause::NONE, NAN, NAN, msg);
      return;                                   // reject the whole message
    }
    cand.*f.member = x;
  }
  applyLimits(cand, "mqtt");
}

// Every incoming message: controller check-ins, or new limits from the hub.
static void mqttCallback(char* topic, byte* payload, unsigned int length) {
  JsonDocument doc;
  const DeserializationError err = deserializeJson(doc, (const char*)payload, length);
  if (err) {
    Serial.printf("[MQTT] ignored bad JSON on %s: %s\n", topic, err.c_str());
    return;
  }

  // ctrl/<name>/heartbeat or ctrl/<name>/status: a controller checking in.
  // The broker's ACL guarantees <name> is the login that sent it.
  if (strncmp(topic, "ctrl/", 5) == 0) {
    const char* name = topic + 5;
    const char* slash = strchr(name, '/');
    const size_t len = slash ? (size_t)(slash - name) : 0;
    if (len == 0 || len >= sizeof(CtrlInfo::name)) return;
    char ctrlName[sizeof(CtrlInfo::name)];
    memcpy(ctrlName, name, len);
    ctrlName[len] = '\0';
    controllersOnMessage(ctrlName, strcmp(slash, "/status") == 0, doc);
    return;
  }
  if (strcmp(topic, topicConfig) == 0) applyConfigJson(doc);
}

// =============================== CONNECTIONS =================================
// Log Wi-Fi drops and reconnects. If auto-reconnect hasn't worked after
// WIFI_RETRY_MS, start the connection over.
static void wifiService() {
  static bool wasConnected = false;
  static uint32_t lostAtMs = 0;
  const uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (!wasConnected) {
      wasConnected = true;
      Serial.printf("[WIFI] connected, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    }
    return;
  }
  if (wasConnected) {
    wasConnected = false;
    lostAtMs = now;
    Serial.println("[WIFI] lost connection (auto-reconnecting; safety keeps running)");
  }
  if (now - lostAtMs >= WIFI_RETRY_MS) {   // auto-reconnect hasn't worked: start over
    lostAtMs = now;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

// Keep MQTT up: handle incoming messages and send queued events while
// connected; otherwise try to reconnect every MQTT_RETRY_MS.
static void mqttService() {
  static uint32_t lastTryMs = 0;
  static bool tried = false;
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqttClient.connected()) {
    mqttClient.loop();
    flushOutbox();
    return;
  }
  const uint32_t now = millis();
  if (tried && now - lastTryMs < MQTT_RETRY_MS) return;
  tried = true;
  lastTryMs = now;

  Serial.printf("[MQTT] connecting to %s:%u as %s ... ", MQTT_BROKER, (unsigned)MQTT_PORT, deviceId);
  IPAddress brokerIp;
  if (!brokerIp.fromString(MQTT_BROKER) && WiFi.hostByName(MQTT_BROKER, brokerIp) != 1) {
    Serial.println("can't resolve MQTT_BROKER");
    return;
  }
  // 1) TLS: connect to the Pi's IP and verify its certificate (our CA, name
  //    TLS_SERVER_NAME). Nothing, including the password, is sent until this passes.
  if (!espClient.connect(brokerIp, MQTT_PORT, TLS_SERVER_NAME, MQTT_CA_CERT, nullptr, nullptr)) {
    char err[100];
    espClient.lastError(err, sizeof err);
    Serial.printf("TLS failed (%s). Check MQTT_CA_CERT / MQTT_PORT 8883.\n", err);
    espClient.stop();
    return;
  }
  // 2) MQTT over that connection. PubSubClient sees the socket is already open
  //    and uses it. Username = device id (the broker's ACL keys on it).
  //    Last will: if we vanish, the broker publishes OFFLINE for us.
  if (mqttClient.connect(deviceId, deviceId, MQTT_PASSWORD, topicStatus, 1, true, "OFFLINE")) {
    Serial.println("ok");
    mqttClient.publish(topicStatus, "ONLINE", true);
    mqttClient.subscribe(topicConfig, 1);
    mqttClient.subscribe(TOPIC_CTRL_HEARTBEATS, 0);
    mqttClient.subscribe(TOPIC_CTRL_STATUSES, 1);
    publishHeartbeat();   // tell the Pi our state right away
    flushOutbox();
  } else {
    const int rc = mqttClient.state();
    Serial.printf("failed (rc=%d%s), retry in %lu s\n", rc,
                  (rc == MQTT_CONNECT_BAD_CREDENTIALS || rc == MQTT_CONNECT_UNAUTHORIZED)
                      ? ": check DEVICE_ID / MQTT_PASSWORD in secrets.h" : "",
                  (unsigned long)(MQTT_RETRY_MS / 1000));
    espClient.stop();
  }
}

// ================================= PUBLIC ====================================
// iot/<DEVICE_ID>/heartbeat, event, status and config
static void buildTopics() {
  snprintf(topicHeartbeat, sizeof topicHeartbeat, "iot/%s/heartbeat", deviceId);
  snprintf(topicEvent,     sizeof topicEvent,     "iot/%s/event",     deviceId);
  snprintf(topicStatus,    sizeof topicStatus,    "iot/%s/status",    deviceId);
  snprintf(topicConfig,    sizeof topicConfig,    "iot/%s/config",    deviceId);
}

// Start Wi-Fi and set up the MQTT client. Waits for neither.
void networkBegin() {
  buildTopics();
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);             // lower latency for trip messages
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  // Keep every blocking step of a (re)connect short, so the worst case
  // (3 + 5 + 3 s) stays well under the watchdog. The defaults are 30 s and 120 s.
  espClient.setTimeout(TLS_CONNECT_TIMEOUT_S);
  espClient.setHandshakeTimeout(TLS_HANDSHAKE_TIMEOUT_S);
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);   // unused: mqttService() opens the TLS socket itself
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(768);
  mqttClient.setKeepAlive(5);       // broker notices we're gone (and sends OFFLINE) within ~8 s
  mqttClient.setSocketTimeout(MQTT_SOCKET_TIMEOUT_S);
}

// Every loop(): events out, connection upkeep, controller timeouts.
void networkService() {
  drainEvents();
  wifiService();
  mqttService();
  controllersSweep();   // after mqttService(), which may have just handled check-ins
  // Yellow LED off only when at least one controller has checked in and none has gone quiet.
  const CtrlCounts c = controllersCount();
  ctrlLinkOk = mqttClient.connected() && c.known() > 0 && c.lost == 0;
}

// Connection state for the OLED and the STATUS command
NetStatus networkStatus() {
  NetStatus n;
  n.wifi          = WiFi.status() == WL_CONNECTED;
  n.mqtt          = mqttClient.connected();
  n.ctrl          = controllersCount();
  n.queuedEvents  = outCount;
  n.droppedEvents = droppedEvents;
  return n;
}
