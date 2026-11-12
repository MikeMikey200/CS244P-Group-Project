#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <ArduinoJson.h>
#include "iot_common.h"
#include "iot_display.h"
#include "mqtt.h"
#include "safety.h"

Adafruit_BMP280 bmp(&Wire);
bool bmpOk = false;
uint32_t heartbeatSequence = 0;

// --- Serial Output Helpers ---
void reply(const String &msg) { Serial.println(msg); }
void error(const String &msg) {
  Serial.print("ERR ");
  Serial.println(msg);
}

// // UART command console
// void printHelp() {
//   Serial.println("Commands (case-insensitive):");
//   Serial.println("  HELP                 this list");
//   Serial.println("  LED <1|2|3> <ON|OFF> red / yellow / green LED");
//   Serial.println("  SERVO <0-180>        move the servo to an angle in degrees");
//   Serial.println("  READ ACCEL           accelerometer x y z in g (register-level I2C)");
//   Serial.println("  READ TEMP            BMP280 temperature (C) and pressure (hPa)");
// }

// // Parse a whole decimal number. Returns false for "", "12abc", "4.5", "-" ...
// bool parseInt(const String &s, long &out) {
//   if (s.length() == 0 || s.length() > 6)
//     return false;
//   unsigned i = (s[0] == '-') ? 1 : 0;
//   if (i == s.length())
//     return false;
//   for (; i < s.length(); i++)
//     if (!isDigit(s[i]))
//       return false;
//   out = s.toInt();
//   return true;
// }

// // Split a line into up to maxTok words separated by spaces. Returns the word count.
// int tokenize(const String &line, String tok[], int maxTok) {
//   int n = 0;
//   int i = 0;
//   const int L = line.length();
//   while (i < L && n < maxTok + 1) {
//     while (i < L && line[i] == ' ')
//       i++;
//     if (i >= L)
//       break;
//     int j = i;
//     while (j < L && line[j] != ' ')
//       j++;
//     if (n < maxTok)
//       tok[n] = line.substring(i, j);
//     n++;
//     i = j;
//   }
//   return n; // may be maxTok+1: "too many words"
// }

// void handleCommand(String line) {
//   line.trim();
//   line.toUpperCase();
//   if (line.length() == 0)
//     return;

//   String t[4];
//   int n = tokenize(line, t, 3);
//   if (n > 3)
//   {
//     error("too many words. Type HELP");
//     return;
//   }

//   if (t[0] == "HELP" && n == 1)
//   {
//     printHelp();
//     return;
//   }

//   if (t[0] == "LED")
//   {
//     if (n != 3)
//     {
//       error("usage: LED <1|2|3> <ON|OFF>");
//       return;
//     }

//     long num;
//     if (!parseInt(t[1], num) || num < 1 || num > 3)
//     {
//       error("usage: LED <1|2|3> <ON|OFF>");
//       return;
//     }

//     bool state;
//     if (t[2] == "ON")
//     {
//       state = true;
//     }
//     else if (t[2] == "OFF")
//     {
//       state = false;
//     }
//     else
//     {
//       error("usage: LED <1|2|3> <ON|OFF>");
//       return;
//     }

//     digitalWrite(LED_PINS[num - 1], state ? HIGH : LOW);
//     reply(String("OK LED ") + num + " " + t[2]);

//     return;
//   }

//   if (t[0] == "SERVO")
//   {
//     if (n != 2)
//     {
//       error("usage: SERVO <0-180>");
//       return;
//     }

//     long angle;
//     if (!parseInt(t[1], angle) || angle < 0 || angle > 180)
//     {
//       error("usage: SERVO <0-180>");
//       return;
//     }

//     int pulse = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
//     ledcWrite(SERVO_CH, usToDuty(pulse));
//     servoAngle = angle;
//     reply(String("OK SERVO ") + angle);

//     return;
//   }

//   if (t[0] == "READ" && n == 2 && t[1] == "ACCEL")
//   {
//     AccelG a;
//     if (!readAccelG(a))
//     {
//       error("MPU-6050 not responding");
//       return;
//     }

//     float mag = sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
//     reply(String("ACCEL x=") + String(a.x, 2) + " y=" + String(a.y, 2) + " z=" + String(a.z, 2) + " g |a|=" + String(mag));

//     return;
//   }

//   if (t[0] == "READ" && n == 2 && t[1] == "TEMP")
//   {
//     if (!bmpOk)
//     {
//       error("BMP280 not found");
//       return;
//     }

//     float temp = bmp.readTemperature();
//     float pressure = bmp.readPressure() / 100.0;
//     reply(String("TEMP ") + String(temp, 1) + " C PRESS " + String(pressure, 1) + " hPa");

//     return;
//   }

//   error("unknown command '" + line + "'. Type HELP");
// }

// // Collect characters without blocking; run a command at each newline. (Given.)
// void pollConsole() {
//   static String buf;
//   while (Serial.available())
//   {
//     char c = (char)Serial.read();
//     if (c == '\r')
//       continue;
//     if (c == '\n')
//     {
//       handleCommand(buf);
//       buf = "";
//       continue;
//     }
//     if (buf.length() >= 60)
//     {
//       error("line too long (max 60 characters)");
//       buf = "";
//       continue;
//     }
//     buf += c;
//   }
// }

// ============================================================================================

void setup() {
  iotStartSerial("Smart Equipment Safety Interlock");
  iotInitI2C();
  iotInitSPI();
  iotInitDisplay();

  bmpOk = bmp.begin(IoTPins::BMP280_ADDR);
  Serial.println(bmpOk ? "BMP280 OK at 0x76" : "BMP280 not found (check SDO->GND, CSB->3V3)");

  initSafety();
  startSafetyTask();

  setupWifi();
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512); // required for the heartbeat JSON payload ~300 ish bytes

  // printHelp();
  // Serial.print("> ");
}

void loop() {
  // pollConsole();
  static uint32_t lastDraw = 0;
  static uint32_t lastHeartbeat = 0;

  if (!mqttClient.connected())
  {
    mqttConnect();
  }
  mqttClient.loop();

  // immediately publish any safety event in the queue that is pending
  SafetyEvent event;
  while ((event = consumePendingEvent()).pending) {
    JsonDocument doc;
    doc["dev"] = DEVICE_ID;
    doc["event"] = event.eventType;
    doc["cause"] = event.cause;
    doc["value"] = serialized(String(event.value, 2));
    doc["limit"] = serialized(String(event.limit, 2));
    doc["up"] = millis();
    doc["ageMs"] = millis() - event.timestampMs;

    char eventBuf[256];
    size_t len = serializeJson(doc, eventBuf);
    mqttClient.publish(TOPIC_EVENT, eventBuf, len);
  }

  // check with MQTT broker Raspberry Pi every second
  if (iotEvery(1000, lastHeartbeat)) {
    TelemetrySnapshot snap = getTelemetrySnapshot(true); // resets interval peakG & maxLoopUs
    float tempC = bmpOk ? bmp.readTemperature() : 0.0f;

    JsonDocument doc;
    doc["dev"] = DEVICE_ID;
    doc["seq"] = heartbeatSequence++;
    doc["up"] = millis();
    doc["state"] = safetyStateToString(snap.state);
    doc["cause"] = snap.cause;
    doc["tilt"] = serialized(String(snap.tiltDegree, 2));
    doc["vib"] = serialized(String(snap.vibRms, 3));
    doc["peak"] = serialized(String(snap.peakG, 2));
    doc["ready"] = true;
    doc["sensorok"] = snap.sensorOk;
    doc["tempC"] = serialized(String(tempC, 1));
    doc["rssi"] = WiFi.RSSI();
    doc["trips"] = snap.trips;
    doc["maxLoopUs"] = snap.maxLoopUs;

    // Nested "lim" object matching your report's heartbeat schema
    JsonObject lim = doc["lim"].to<JsonObject>();
    lim["tilt"] = serialized(String(snap.config.tiltLimitDegree, 1));
    lim["vib"] = serialized(String(snap.config.vibrationLimitG, 2));
    lim["impact"] = serialized(String(snap.config.impactLimitG, 2));

    char hbBuf[512];
    size_t len = serializeJson(doc, hbBuf);
    mqttClient.publish(TOPIC_HEARTBEAT, hbBuf, len);
  }

  // check sensor data for safety
  if (iotEvery(200, lastDraw)) {
    TelemetrySnapshot snap = getTelemetrySnapshot(false);

    String line1 = String("State: ") + safetyStateToString(snap.state);
    String line2 = (snap.state == TRIPPED)
                       ? ("CAUSE: " + snap.cause)
                       : ("Tilt: " + String(snap.tiltDegree, 1) + " deg");
    String line3 = "Vib: " + String(snap.vibRms, 2) + "g Pk: " + String(snap.peakG, 2) + "g";
    String line4 = "";

    iotDisplayLines(line1, line2, line3, line4);
  }
}
