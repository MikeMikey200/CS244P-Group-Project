#pragma once
// Copy this file to include/secrets.h and fill it in.
// secrets.h is in .gitignore. Never commit real passwords.

// Wi-Fi network the ESP32 joins
#define WIFI_SSID      "your-wifi-name"
#define WIFI_PASSWORD  "your-wifi-password"

// The Raspberry Pi running Mosquitto (setup.sh prints its IP)
#define MQTT_BROKER    "192.168.1.100"
#define MQTT_PORT      8883            // MQTT over TLS

// This device's id. It is also its MQTT username: the broker only lets it
// publish under iot/<DEVICE_ID>/..., so it must match a name you gave pi/setup.sh.
#define DEVICE_ID      "esp32-01"
// Printed by pi/setup.sh for this device.
#define MQTT_PASSWORD  "paste-the-password-from-setup.sh"

// The Pi's CA certificate, printed by pi/setup.sh. Not secret, but specific to
// your Pi: the ESP32 won't talk to a broker whose certificate this CA didn't sign.
static const char MQTT_CA_CERT[] = R"PEM(
-----BEGIN CERTIFICATE-----
paste the certificate printed by setup.sh here
-----END CERTIFICATE-----
)PEM";
