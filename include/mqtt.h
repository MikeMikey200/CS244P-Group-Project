#pragma once
#ifndef IOT_MQTT_H
#define IOT_MQTT_H

#include <WiFi.h>
#include <WiFiClientSecure.h>   // required for TLS
#include <PubSubClient.h>	    // required for MQTT

// --- Wi-Fi & MQTT Configuration ---
extern const char *WIFI_SSID;
extern const char *WIFI_PASSWORD;
extern const char *MQTT_BROKER; 	    // need to replace with raspberry pi ip address for connection
extern const int   MQTT_PORT;			    // secured MQTT over TLS port

// --- Device ID & Credential ---
extern const char *DEVICE_ID;
extern const char *MQTT_USERNAME;
extern const char *MQTT_PASSWORD;	    // need actual password

// --- MQTT Topics / Routing Addresses ---
extern const char *TOPIC_CONFIG;		// reserve for configuration messages from Raspberry Pi
extern const char *TOPIC_HEARTBEAT;     // reserve as heartbeat every second
extern const char *TOPIC_EVENT;			// reserve to broadcast critical safety triggers
extern const char *TOPIC_STATUS;		// reserve to publish device status

// --- Raspberry Pi Certificate Authority ---
extern const char *PI_CA_CERT;

extern WiFiClientSecure espClient;
extern PubSubClient mqttClient;

/**
 * Receive MQTT messages from Raspberry Pi 
 * Expects JSON payload on TOPIC_CONFIG
 * {
 *      "tiltLimitDeg": 25,
 *      "tiltHoldMs": 1000,
 *      "vibLimitG": 0.5,
 *      "vibWindows": 3,
 *      "impactLimitG": 2.5,
 *      "impactSamples": 2,
 *      "warnFraction": 0.7
 * }
 */
void mqttCallback(char *topic, byte *payload, unsigned int length);

/**
 * Connect to MQTT Raspberry Pi
 * RC Status Code
 * -2: Network connection failed (bad IP, port, or firewall/broker offline)
 * -1: Client is disconnected
 * 4: Bad username or password
 * 5: Client is not authorized to connect
 */
void mqttConnect();

/**
 * Setup Wi-Fi, NTP Clock, and TLS Certificate
 * Wifi Status Code
 * 0	WL_IDLE_STATUS			Wi-Fi is in the process of changing states
 * 1	WL_NO_SSID_AVAIL		Configured SSID cannot be reached / not found
 * 2	WL_SCAN_COMPLETED		Network scan is completed
 * 3	WL_CONNECTED				Successfully connected to a Wi-Fi access point (Normal state)
 * 4	WL_CONNECT_FAILED		Connection failed (wrong password or error)
 * 5	WL_CONNECTION_LOST	The connection was lost
 * 6	WL_DISCONNECTED			Device is not connected to a network (Common on boot)
 */
void setupWifi();

#endif // IOT_MQTT_H