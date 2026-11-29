// MQTT topics: iot/<id>/heartbeat (every second), iot/<id>/event (TRIP = shut down),
// iot/<id>/status (ONLINE / OFFLINE as the last will). Runs in loop() only.
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "network.h"
#include "config.h"
#include "types.h"
#include "shared.h"
#include "secrets.h"

const char* const deviceId = DEVICE_ID;

static WiFiClientSecure tlsClient;
static PubSubClient mqttClient(tlsClient);
static char topicHeartbeat[64], topicEvent[64], topicStatus[64];
static uint32_t lastConnectAttemptMs = 0;
static bool connectAttempted = false;

static float round2(float value) { return roundf(value * 100.0f) / 100.0f; }
static float round3(float value) { return roundf(value * 1000.0f) / 1000.0f; }

static void publishJson(const char* topic, JsonDocument& doc) {
  char json[384];
  const size_t jsonLength = serializeJson(doc, json, sizeof json);
  mqttClient.publish(topic, (const uint8_t*)json, jsonLength, false);
}

void publishHeartbeat() {
  const Snapshot snap = readSnapshot(true);
  if (!mqttClient.connected()) return;
  JsonDocument doc;
  doc["dev"]   = deviceId;
  doc["state"] = stateName(snap.state);
  doc["cause"] = causeName(snap.cause);
  doc["tilt"]  = round2(snap.tiltDeg);
  doc["vib"]   = round3(snap.vibRms);
  doc["peak"]  = round2(snap.peakDynamicG);
  doc["lim"]["tilt"]   = TILT_LIMIT_DEG;
  doc["lim"]["vib"]    = VIB_LIMIT_G;
  doc["lim"]["impact"] = IMPACT_LIMIT_G;
  publishJson(topicHeartbeat, doc);
}

// Print each event, and send it if connected (an event raised while offline is not sent).
static void sendEvents() {
  Event event;
  while (popEvent(event)) {
    JsonDocument doc;
    doc["dev"]   = deviceId;
    doc["event"] = evName(event.type);
    if (event.cause != Cause::NONE) doc["cause"] = causeName(event.cause);
    if (!isnan(event.value)) doc["value"] = round3(event.value);
    if (!isnan(event.limit)) doc["limit"] = round3(event.limit);
    if (event.type == EvType::ACK) doc["ackMs"] = event.ackMs;
    if (event.detail[0]) doc["detail"] = event.detail;
    serializeJson(doc, Serial);
    Serial.println();
    if (mqttClient.connected()) publishJson(topicEvent, doc);
  }
}

// TLS first (the broker's certificate must be signed by our CA under TLS_SERVER_NAME, before the
// password is sent), then MQTT with a last will of OFFLINE. Retries every MQTT_RETRY_MS.
static void mqttService() {
  if (mqttClient.connected()) {
    mqttClient.loop();
    return;
  }
  if (WiFi.status() != WL_CONNECTED) return;
  if (connectAttempted && millis() - lastConnectAttemptMs < MQTT_RETRY_MS) return;
  connectAttempted = true;
  lastConnectAttemptMs = millis();

  IPAddress brokerIp;
  if (!brokerIp.fromString(MQTT_BROKER) && WiFi.hostByName(MQTT_BROKER, brokerIp) != 1) return;
  if (!tlsClient.connect(brokerIp, MQTT_PORT, TLS_SERVER_NAME, MQTT_CA_CERT, nullptr, nullptr)) {
    Serial.println("[MQTT] TLS failed: check MQTT_CA_CERT and MQTT_BROKER in secrets.h");
    tlsClient.stop();
    return;
  }
  if (mqttClient.connect(deviceId, deviceId, MQTT_PASSWORD, topicStatus, 1, true, "OFFLINE")) {
    Serial.println("[MQTT] connected");
    mqttClient.publish(topicStatus, "ONLINE", true);
    publishHeartbeat();
  } else {
    Serial.printf("[MQTT] login failed (rc=%d): check DEVICE_ID and MQTT_PASSWORD\n", mqttClient.state());
    tlsClient.stop();
  }
}

void networkBegin() {
  snprintf(topicHeartbeat, sizeof topicHeartbeat, "iot/%s/heartbeat", deviceId);
  snprintf(topicEvent,     sizeof topicEvent,     "iot/%s/event",     deviceId);
  snprintf(topicStatus,    sizeof topicStatus,    "iot/%s/status",    deviceId);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);   // lower latency for trips
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  // Short timeouts keep a reconnect (3 + 5 + 3 s at worst) under the watchdog.
  tlsClient.setTimeout(TLS_CONNECT_TIMEOUT_S);
  tlsClient.setHandshakeTimeout(TLS_HANDSHAKE_TIMEOUT_S);
  mqttClient.setKeepAlive(5);   // the broker sends our OFFLINE within ~8 s of us vanishing
  mqttClient.setSocketTimeout(MQTT_SOCKET_TIMEOUT_S);
}

void networkService() {
  sendEvents();
  mqttService();
  brokerConnected = mqttClient.connected();
}

bool wifiConnected() { return WiFi.status() == WL_CONNECTED; }
bool mqttConnected() { return mqttClient.connected(); }
