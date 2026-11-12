#include <ArduinoJson.h>
#include "mqtt.h"
#include "safety.h"

// --- Wi-Fi & MQTT Configuration ---
const char *WIFI_SSID     = "WIFI_SSID";
const char *WIFI_PASSWORD = "WIFI_PASSWORD";
const char *MQTT_BROKER   = "127.0.0.1";      // Replace with Raspberry Pi 5 IP address
const int   MQTT_PORT     = 8883;             // Secured MQTT over TLS port[cite: 3]

// --- Device ID & Credentials ---
const char *DEVICE_ID     = "esp32-01";
const char *MQTT_USERNAME = "esp32-01";
const char *MQTT_PASSWORD = "1234567890";     // Replace with actual device password[cite: 1]

// --- MQTT Topics / Routing Addresses ---
const char *TOPIC_CONFIG    = "iot/esp32-01/config";
const char *TOPIC_HEARTBEAT = "iot/esp32-01/heartbeat";
const char *TOPIC_EVENT     = "iot/esp32-01/event";
const char *TOPIC_STATUS    = "iot/esp32-01/status";

// --- Raspberry Pi Certificate Authority ---
const char *PI_CA_CERT = R"EOF(
-----BEGIN CERTIFICATE-----
TODO RASPBERRY PI CA CERTIFICATE
-----END CERTIFICATE-----
)EOF";

// --- Global Client Instances ---
WiFiClientSecure espClient;
PubSubClient mqttClient(espClient);

// TODO make sure the JSON field are correct to the proposal, this is just temporary
void publishEvent(const String& eventType, const String& cause, float val, float lim) {
  String payload = "{";
  payload += "\"dev\":\"" + String(DEVICE_ID) + "\",";
  payload += "\"event\":\"" + eventType + "\",";
  payload += "\"cause\":\"" + cause + "\",";
  payload += "\"value\":" + String(val, 2) + ",";
  payload += "\"limit\":" + String(lim, 2) + ",";
  payload += "\"up\":" + String(millis()) + ",";
  payload += "\"ageMs\":0"; // not sure what does ageMs field mean need further clarification
  payload += "}";

  mqttClient.publish(TOPIC_EVENT, payload.c_str());
}

void mqttCallback(char *topic, byte *payload, unsigned int length) {
	String message;
	message.reserve(length);
	for (unsigned int i = 0; i < length; i++) {
		message += (char)payload[i];
	}

	Serial.println("MQTT Message arrived [" + String(topic) + "] " + message);

	if (String(topic) == TOPIC_CONFIG)
	{
		JsonDocument doc;
		DeserializationError error = deserializeJson(doc, payload, length);
		if (error) {
			Serial.print("Failed to parse MQTT config: ");
			Serial.println(error.c_str());
			publishEvent("CONFIG_REJECTED", "INVALID_JSON", 0.0f, 0.0f);
			return;
		}

		TelemetrySnapshot snap = getTelemetrySnapshot(false);
		SafetyConfig nextConfig = snap.config;

		if (doc["tiltLimitDegree"].is<float>()) nextConfig.tiltLimitDegree = doc["tiltLimitDegree"].as<float>();
		if (doc["tiltHoldMs"].is<uint32_t>()) nextConfig.tiltHoldMs = doc["tiltHoldMs"].as<uint32_t>();
		if (doc["vibrationLimitG"].is<float>()) nextConfig.vibrationLimitG = doc["vibrationLimitG"].as<float>();
		if (doc["vibrationWindows"].is<int>()) nextConfig.vibrationWindows = doc["vibrationWindows"].as<int>();
		if (doc["impactLimitG"].is<float>()) nextConfig.impactLimitG = doc["impactLimitG"].as<float>();
		if (doc["impactSamples"].is<int>()) nextConfig.impactSamples = doc["impactSamples"].as<int>();
		if (doc["warnFraction"].is<float>()) nextConfig.warnFraction = doc["warnFraction"].as<float>();
		
		if (updateSafetyConfig(nextConfig)) {
			Serial.println("Config updated successfully");
		} else {
			Serial.println("Config rejected: value out of allowed range.");
			publishEvent("CONFIG_REJECTED", "OUT_OF_RANGE", 0.0f, 0.0f);
		}
	}
}

void mqttConnect()
{
	while (!mqttClient.connected()) {
		Serial.print("Attempting MQTT connection...");
		// Param: clientId, username, password, willTopic, willQos, willRetain, willMessage
		// willTopic broker will automatically publish this message in case of ESP32 loses power, crashes, or wifi drop
		// willQos = 1 because the broker must acknowledge receipt of the will message
		// willRetain = true because broker need to save OFFLINE status
		if (mqttClient.connect(DEVICE_ID, MQTT_USERNAME, MQTT_PASSWORD, TOPIC_STATUS, 1, true, "OFFLINE")) {
			Serial.println("connected");
			// publish retained ONLINE status
			mqttClient.publish(TOPIC_STATUS, "ONLINE", true);
			mqttClient.subscribe(TOPIC_CONFIG);
		} else {
			Serial.println("failed, rc=" + String(mqttClient.state()) + " try again in 5 seconds");
			delay(5000);
		}
	}
}

void setupWifi() {
	delay(10);
	Serial.println("Connecting to " + String(WIFI_SSID));
	WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
	while (WiFi.status() != WL_CONNECTED) {
		delay(500);
		Serial.print(".");
	}

	Serial.println("\nWi-Fi connected. IP Address: " + WiFi.localIP().toString());
	
	// syncing up clock via NTP so TLS certificate expiration checks succeed
	Serial.print("Syncing NTP time");
	// might need to change the offset if needed for the Raspberry Pi 5
	configTime(0, 0, "pool.ntp.org", "time.nist.gov");

	uint32_t ntpStart = millis();
	// willing to wait for 10s before timeout, 1700000000 is a large unix timestamp around ~November 2023
	while (time(nullptr) < 1700000000 && (millis() - ntpStart) < 10000) {
		delay(250);
		Serial.print(".");
	}

	if (time(nullptr) < 1700000000) {
		Serial.println("\nNTP sync timed out! TLS handshake may fail.");
	} else {
		Serial.println("\nNTP synced!");
	}

	espClient.setCACert(PI_CA_CERT);
}