#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include "iot_common.h"
#include "iot_display.h"
#include <WiFi.h>
#include <PubSubClient.h> // required for MQTT

// --- Wi-Fi & MQTT Configuration ---
const char* WIFI_SSID     = "WIFI_SSID";
const char* WIFI_PASSWORD = "WIFI_PASSWORD";
const char* MQTT_BROKER   = "127.0.0.1"; // need to replace with raspberry pi ip address for connection
const int   MQTT_PORT     = 1883; // i believed this is raspberry pi mqtt default port based on google search

WiFiClient espClient;
PubSubClient mqttClient(espClient);

// --- MQTT Topics / Routing Addresses ---
const char* TOPIC_CONFIG    = "iot/config";     // reserve for configuration messages from Raspberry Pi
const char* TOPIC_HEARTBEAT = "iot/heartbeat";  // reserve as heartbeat every second
const char* TOPIC_EVENT     = "iot/event";      // reserve to broadcast critical safety triggers

// --- Safety State / Thresholds ---
bool criticalFailure = false; // apparently this should be started as true in the proposal?
float maxTilt = 99.0f;        // maximum tilt threshold in degrees

// ---------------- MPU-6050 registers (datasheet: MPU-6000/6050 Register Map) ----------------
constexpr uint8_t MPU_PWR_MGMT_1   = 0x6B;  // write 0x00 to wake the chip (it boots asleep)
constexpr uint8_t MPU_WHO_AM_I     = 0x75;  // should read 0x68
constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;  // 6 bytes: XH XL YH YL ZH ZL (big-endian, signed)
constexpr float   ACCEL_LSB_PER_G  = 16384.0f;  // full-scale range +/-2 g (the power-on default)

// ---------------- Servo ----------------
constexpr int SERVO_CH = 2, SERVO_HZ = 50, SERVO_RES_BITS = 16;
constexpr int SERVO_MIN_US = 600, SERVO_MAX_US = 2400;
uint32_t usToDuty(int us) { return (uint32_t)us * 65536 / 20000; }

Adafruit_BMP280 bmp(&Wire);
bool bmpOk = false;
const uint8_t LED_PINS[3] = {IoTPins::LED_1, IoTPins::LED_2, IoTPins::LED_3};
int servoAngle = 90;

struct AccelG { float x, y, z; };

// --- Serial Output Helpers ---
void reply(const String& msg) { Serial.println(msg); }
void error(const String& msg) { Serial.print("ERR "); Serial.println(msg); }

// Write one byte to a register. (Given: use it as a model for mpuReadRegs.)
bool mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;   // 0 = the chip ACKed every byte
}

// Read `len` consecutive registers starting at `reg` into buf. Returns true on success.
bool mpuReadRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);

  uint8_t request = Wire.requestFrom(IoTPins::MPU6050_ADDR, len);
  if (request < len) {
    return false;
  }

  for (int i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }

  return true;
}

// Read the accelerometer and convert to g.
bool readAccelG(AccelG& a) {
  uint8_t raw[6];
  if (!mpuReadRegs(MPU_ACCEL_XOUT_H, raw, 6)) return false;
  int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

  a.x = ax / ACCEL_LSB_PER_G;
  a.y = ay / ACCEL_LSB_PER_G;
  a.z = az / ACCEL_LSB_PER_G;

  return true;
}

// Receive MQTT messages from Raspberry Pi
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message;
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }

  reply("MQTT Message arrived [" + String(topic) + "] " + message);

  if (String(topic) == TOPIC_CONFIG) {
    // handle config messages here such as thresholds for critical failure and shutdown
    // TODO
  }
}

// Connect to MQTT Raspberry Pi
void mqttConnect() {
  while(!mqttClient.connected()) {
    Serial.print("Attempting MQTT connection...");
    String clientId = "ESP32SafetyMonitor - Frederick"; // some unique client ID
    if (mqttClient.connect(clientId.c_str())) {
      mqttClient.subscribe(TOPIC_CONFIG);
    } else {
      reply("failed, rc=" + String(mqttClient.state()) + " try again in 5 seconds");
      delay(5000);
    }
  }
}

// setup wifi
void setupWifi() {
  delay(10);
  reply("Connecting to " + String(WIFI_SSID));
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  reply("");
  reply("Wifi connected");
  reply("IP Address: " + WiFi.localIP().toString());
}

void checkSafety(const AccelG& a) {
  // check accelerometer readings for critical failure and shutdown thresholds
}

// UART command console
void printHelp() {
  Serial.println("Commands (case-insensitive):");
  Serial.println("  HELP                 this list");
  Serial.println("  LED <1|2|3> <ON|OFF> red / yellow / green LED");
  Serial.println("  SERVO <0-180>        move the servo to an angle in degrees");
  Serial.println("  READ ACCEL           accelerometer x y z in g (register-level I2C)");
  Serial.println("  READ TEMP            BMP280 temperature (C) and pressure (hPa)");
}

// Parse a whole decimal number. Returns false for "", "12abc", "4.5", "-" ...
bool parseInt(const String& s, long& out) {
  if (s.length() == 0 || s.length() > 6) return false;
  unsigned i = (s[0] == '-') ? 1 : 0;
  if (i == s.length()) return false;
  for (; i < s.length(); i++) if (!isDigit(s[i])) return false;
  out = s.toInt();
  return true;
}

// Split a line into up to maxTok words separated by spaces. Returns the word count.
int tokenize(const String& line, String tok[], int maxTok) {
  int n = 0; int i = 0; const int L = line.length();
  while (i < L && n < maxTok + 1) {
    while (i < L && line[i] == ' ') i++;
    if (i >= L) break;
    int j = i;
    while (j < L && line[j] != ' ') j++;
    if (n < maxTok) tok[n] = line.substring(i, j);
    n++; i = j;
  }
  return n;   // may be maxTok+1: "too many words"
}

void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;

  String t[4];
  int n = tokenize(line, t, 3);
  if (n > 3) { error("too many words. Type HELP"); return; }

  if (t[0] == "HELP" && n == 1) { printHelp(); return; }

  if (t[0] == "LED") {
    if (n != 3) {
      error("usage: LED <1|2|3> <ON|OFF>");
      return;
    }

    long num;
    if(!parseInt(t[1], num) || num < 1 || num > 3) {
      error("usage: LED <1|2|3> <ON|OFF>");
      return;
    }
    
    bool state;
    if (t[2] == "ON") {
      state = true;
    } else if (t[2] == "OFF") {
      state = false;
    } else {
      error("usage: LED <1|2|3> <ON|OFF>");
      return;
    }

    digitalWrite(LED_PINS[num-1], state ? HIGH : LOW);
    reply(String("OK LED ") + num + " " + t[2]);

    return;
  }

  if (t[0] == "SERVO") {
    if (n != 2) {
      error("usage: SERVO <0-180>");
      return;
    }

    long angle;
    if (!parseInt(t[1], angle) || angle < 0 || angle > 180) {
      error("usage: SERVO <0-180>");
      return;
    }

    int pulse = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
    ledcWrite(SERVO_CH, usToDuty(pulse));
    servoAngle = angle;
    reply(String("OK SERVO ") + angle);

    return;
  }

  if (t[0] == "READ" && n == 2 && t[1] == "ACCEL") {
    AccelG a;
    if (!readAccelG(a)) {
      error("MPU-6050 not responding");
      return;
    }

    float mag = sqrt(a.x*a.x + a.y*a.y + a.z*a.z);
    reply(String("ACCEL x=") + String(a.x, 2) + " y=" + String(a.y, 2) + " z=" + String(a.z, 2) + " g |a|=" + String(mag));

    return;
  }

  if (t[0] == "READ" && n == 2 && t[1] == "TEMP") {
    if (!bmpOk) {
      error("BMP280 not found");
      return;
    }

    float temp = bmp.readTemperature();
    float pressure = bmp.readPressure() / 100.0;
    reply(String("TEMP ") + String(temp, 1) + " C PRESS " + String(pressure, 1) + " hPa");

    return;
  }

  error("unknown command '" + line + "'. Type HELP");
}

// Collect characters without blocking; run a command at each newline. (Given.)
void pollConsole() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleCommand(buf); buf = ""; continue; }
    if (buf.length() >= 60) { error("line too long (max 60 characters)"); buf = ""; continue; }
    buf += c;
  }
}

// ============================================================================================

void setup() {
  iotStartSerial("Lab 3: Serial Communication");
  iotInitI2C();
  iotInitSPI();
  iotInitDisplay();

  for (uint8_t p : LED_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  ledcSetup(SERVO_CH, SERVO_HZ, SERVO_RES_BITS);
  ledcAttachPin(IoTPins::SERVO_PWM, SERVO_CH);
  ledcWrite(SERVO_CH, usToDuty(1500));

  bmpOk = bmp.begin(IoTPins::BMP280_ADDR);
  Serial.println(bmpOk ? "BMP280 OK at 0x76" : "BMP280 not found (check SDO->GND, CSB->3V3)");

  mpuWriteReg(MPU_PWR_MGMT_1, 0x00);
  uint8_t who = 0;
  if (mpuReadRegs(MPU_WHO_AM_I, &who, 1)) {
    Serial.print("WHO_AM_I = 0x");
    Serial.println(who, HEX);
  } else {
    error("MPU-6050 not responding (check SDA/SCL wiring and address)");
  }

  setupWifi();
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);

  printHelp();
  Serial.print("> ");
}

void loop() {
  pollConsole();
  static uint32_t lastDraw = 0;
  static uint32_t lastHeartbeat = 0;

  if (!mqttClient.connected()) {
      mqttConnect();
    }
  mqttClient.loop();

  // check with MQTT broker Raspberry Pi every second
  if (iotEvery(1000, lastHeartbeat)) {
    String payload = "{\"status\":\"ONLINE\",\"servoAngle\":" + String(servoAngle) + "}";
    mqttClient.publish(TOPIC_HEARTBEAT, payload.c_str());
  }

  // check sensor data for safety
  if (iotEvery(200, lastDraw)) {
    AccelG a;
    if (!readAccelG(a)) {
      a = {0, 0, 0};
    }

    checkSafety(a);

    String tempLine = bmpOk ? "T " + String(bmp.readTemperature(), 1) + "C" : String("T --.-C");

    iotDisplayLines("Lab 3 dashboard", 
                    "ax " + String(a.x, 2) + " ay " + String(a.y, 2),
                    "az " + String(a.z, 2) + " g",
                    tempLine + " servo " + String(servoAngle));
  }
}
