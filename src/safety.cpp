#include "safety.h"
#include <Wire.h>
#include "iot_pins.h"

namespace {
	// MPU-6050 registers
	constexpr uint8_t MPU_PWR_MGMT_1   = 0x6B;
	constexpr uint8_t MPU_ACCEL_CONFIG = 0x1C;  // Bits [4:3] AFS_SEL: 0=+-2g, 1=+-4g, 2=+-8g, 3=+-16g
  constexpr uint8_t MPU_WHO_AM_I     = 0x75;
  constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;
  constexpr float   ACCEL_LSB_PER_G  = 4096.0f; // 4096 LSB/g for +/-8g full-scale range

	// Servo PWN Configuration
	constexpr int SERVO_CH       			= 2;
  constexpr int SERVO_HZ       			= 50;
  constexpr int SERVO_RES_BITS 			= 16;
  constexpr int SERVO_MIN_US   			= 600;
  constexpr int SERVO_MAX_US   			= 2400;
	constexpr int SERVO_UNLOCKED_DEG 	= 90;
  constexpr int SERVO_LOCKED_DEG   	= 0;

	constexpr int SAMPLE_RATE = 200;
	constexpr uint32_t SAMPLE_PERIOD_MS = 1000 / SAMPLE_RATE;

	// mutex lock protecting shared state between SafetyTask and loop()
	portMUX_TYPE stateMutex = portMUX_INITIALIZER_UNLOCKED;
	
	SafetyConfig config;
	SafetyState currentState 	= NORMAL;
	String tripCause 					= "NONE";
	int currentServoAngle 		= SERVO_UNLOCKED_DEG;

	float lastAx = 0.0f, lastAy = 0.0f, lastAz = 0.0f;
	float currentTiltDegree = 0.0f;
	float currentVibRms  		= 0.0f;
  float intervalPeakG  		= 0.0f;
  uint32_t totalTrips  		= 0;
  uint32_t maxLoopUs   		= 0;
  bool mpuOk           		= false;

	constexpr size_t EVENT_QUEUE_SIZE = 8;
	SafetyEvent eventQueue[EVENT_QUEUE_SIZE];
	size_t eventHead  = 0;
	size_t eventTail  = 0; 
	size_t eventCount = 0; // number of pending events in buffer

	uint32_t usToDuty(int us) {
    return (uint32_t)us * 65536 / 20000;
  }

	void writeServoAngle(int angle, int& currentAngleOut) {
    int pulse = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
    ledcWrite(SERVO_CH, usToDuty(pulse));
    currentAngleOut = angle;
  }
	
	bool mpuWriteReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(IoTPins::MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }

	bool mpuReadRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(IoTPins::MPU6050_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);

    uint8_t request = Wire.requestFrom(IoTPins::MPU6050_ADDR, len);
    if (request < len) return false;
    for (int i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
  }

	bool readAccelG(float& ax, float& ay, float& az) {
    uint8_t raw[6];
    if (!mpuReadRegs(MPU_ACCEL_XOUT_H, raw, 6)) return false;

    int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ry = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t rz = (int16_t)((raw[4] << 8) | raw[5]);

    ax = rx / ACCEL_LSB_PER_G;
    ay = ry / ACCEL_LSB_PER_G;
    az = rz / ACCEL_LSB_PER_G;
    return true;
  }

	// queue asynchronous safety event for MQTT to publish
	void queueEventLocked(const String& type, const String& cause, float val, float lim) {
    eventQueue[eventTail].pending = true;
    eventQueue[eventTail].eventType = type;
    eventQueue[eventTail].cause = cause;
    eventQueue[eventTail].value = val;
    eventQueue[eventTail].limit = lim;
    eventQueue[eventTail].timestampMs = millis();

    eventTail = (eventTail + 1) % EVENT_QUEUE_SIZE;
    if (eventCount < EVENT_QUEUE_SIZE) {
      eventCount++;
    } else {
      eventHead = (eventHead + 1) % EVENT_QUEUE_SIZE;
    }
  }

	// trigger a trip and lock the servo
	void triggerTripLocked(const String& cause, float val, float lim) {
    if (currentState == TRIPPED) {
			return;
		}
    currentState = TRIPPED;
    tripCause = cause;
    totalTrips++;

    writeServoAngle(SERVO_LOCKED_DEG, currentServoAngle);
    queueEventLocked("TRIP", cause, val, lim);
  }

	// FreeRTOS task for monitoring safety conditions
	void safetyTask(void* pvParameters) {
		(void)pvParameters;
		// current FreeRTOS tick count, 1 tick = 1 ms, similarly to millis()
		TickType_t xLastAwakeTime = xTaskGetTickCount();
		// based on the proposal 200 Hz sensor sampling rate so OS tick period is 5 ms
		const TickType_t xPeriod = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);

		uint32_t tiltExceedStartMs = 0;
    int consecutiveImpacts = 0;
    int consecutiveVibWindows = 0;
    double vibSumSq = 0.0;
    int vibSampleCount = 0;
    bool prevAckPressed = false;

		for (;;) {
			uint32_t loopStartUs = micros();

			bool ackPressed = (digitalRead(IoTPins::BUTTON_1) == LOW);
			bool estopPressed = (digitalRead(IoTPins::BUTTON_2) == LOW);

			float ax = 0.0f, ay = 0.0f, az = 0.0f;
			bool sensorReadOk = readAccelG(ax, ay, az);

			// entering critical section
			portENTER_CRITICAL(&stateMutex);
			mpuOk = sensorReadOk;

			if (estopPressed) {
				triggerTripLocked("ESTOP", 1.0f, 1.0f);
			}

			if (sensorReadOk) {
				lastAx = ax;
				lastAy = ay;
				lastAz = az;

				float mag = sqrtf(ax * ax + ay * ay + az * az);
				float dynG = fabsf(mag - 1.0f);
        float tilt = atan2f(sqrtf(ax * ax + ay * ay), fabsf(az)) * (180.0f / PI);

				currentTiltDegree = tilt;
				if (dynG > intervalPeakG) {
					intervalPeakG = dynG;
				}

				// impact check
				if (dynG >= config.impactLimitG) {
					consecutiveImpacts++;
					if (consecutiveImpacts >= config.impactSamples) {
						triggerTripLocked("IMPACT", dynG, config.impactLimitG);
					}
				} else {
					consecutiveImpacts = 0;
				}

				// sustained tilt check
				if (tilt >= config.tiltLimitDegree) {
					if (tiltExceedStartMs == 0) {
						tiltExceedStartMs = millis();
					}
					if (millis() - tiltExceedStartMs >= config.tiltHoldMs) {
						triggerTripLocked("TILT", tilt, config.tiltLimitDegree);
					}
				} else {
					tiltExceedStartMs = 0;
				}

				// 1s vibration check
				vibSumSq += dynG * dynG;
				vibSampleCount++;
				if (vibSampleCount >= SAMPLE_RATE) {
					float rms = sqrtf((float)(vibSumSq / SAMPLE_RATE));
					currentVibRms = rms;
					vibSumSq = 0.0;
					vibSampleCount = 0;

					if (rms >= config.vibrationLimitG) {
						consecutiveVibWindows++;
						if (consecutiveVibWindows >= config.vibrationWindows) {
							triggerTripLocked("VIBRATION", rms, config.vibrationLimitG);
						}
					} else {
						consecutiveVibWindows = 0;
					}
				}

				// early warning check
				bool isWarningLevel = (tilt >= config.tiltLimitDegree * config.warnFraction) ||
                      				(currentVibRms >= config.vibrationLimitG * config.warnFraction) ||
                      				(dynG >= config.impactLimitG * config.warnFraction);

				if (currentState == NORMAL) {
					if (isWarningLevel) {	
						currentState = WARNING;
						queueEventLocked("WARNING", "WARN_" + String((int)(config.warnFraction * 100)) + "PERCENT", tilt, config.tiltLimitDegree * config.warnFraction);
					}
				} else if (currentState == WARNING) {
					if (!isWarningLevel) {
    				currentState = NORMAL;
  				}
				}
			}

			// acknowledge button check
			if (ackPressed && !prevAckPressed && currentState == TRIPPED) {
				bool safeToReset = sensorReadOk && 
													 !estopPressed && 
													 (currentTiltDegree < config.tiltLimitDegree) && 
													 (currentVibRms < config.vibrationLimitG);
				if (safeToReset) {
					currentState = NORMAL;
					tripCause = "NONE";
					writeServoAngle(SERVO_UNLOCKED_DEG, currentServoAngle);
					queueEventLocked("ACK", "MANUAL_RESET", 0.0f, 0.0f);
				} else {
					queueEventLocked("ACK_REJECTED", tripCause, currentTiltDegree, config.tiltLimitDegree);
				}
			}
			prevAckPressed = ackPressed;

			// buzzer check
			if (currentState == NORMAL) {
				digitalWrite(IoTPins::LED_3, HIGH);
        digitalWrite(IoTPins::LED_2, LOW);
        digitalWrite(IoTPins::LED_1, LOW);
				noTone(IoTPins::BUZZER);
			} else if (currentState == WARNING) {
				digitalWrite(IoTPins::LED_3, LOW);
        digitalWrite(IoTPins::LED_2, HIGH);
        digitalWrite(IoTPins::LED_1, LOW);
				noTone(IoTPins::BUZZER);
			} else if (currentState == TRIPPED) {
				digitalWrite(IoTPins::LED_3, LOW);
        digitalWrite(IoTPins::LED_2, LOW);
				bool flash = (millis() / 250) % 2 == 0;
        digitalWrite(IoTPins::LED_1, flash ? HIGH : LOW);
				if (flash) {
					tone(IoTPins::BUZZER, 2000);
				} else {
					noTone(IoTPins::BUZZER);
				}
			}

			uint32_t elapsedUs = micros() - loopStartUs;
			if (elapsedUs > maxLoopUs) {
				maxLoopUs = elapsedUs;
			}
			portEXIT_CRITICAL(&stateMutex);

			// unlike delay(ms), where it has ms + execution time, vTaskDelayUntil() maintains the exact 200 Hz sampling rate
			vTaskDelayUntil(&xLastAwakeTime, xPeriod);
		}
	}
}

void initSafety() {
	pinMode(IoTPins::LED_1, OUTPUT);
  pinMode(IoTPins::LED_2, OUTPUT);
  pinMode(IoTPins::LED_3, OUTPUT);
  digitalWrite(IoTPins::LED_1, LOW);
  digitalWrite(IoTPins::LED_2, LOW);
  digitalWrite(IoTPins::LED_3, LOW);

  pinMode(IoTPins::BUZZER, OUTPUT);
  noTone(IoTPins::BUZZER);

  pinMode(IoTPins::BUTTON_1, INPUT_PULLUP);
  pinMode(IoTPins::BUTTON_2, INPUT_PULLUP);

  ledcSetup(SERVO_CH, SERVO_HZ, SERVO_RES_BITS);
  ledcAttachPin(IoTPins::SERVO_PWM, SERVO_CH);
  writeServoAngle(SERVO_UNLOCKED_DEG, currentServoAngle);

	mpuWriteReg(MPU_PWR_MGMT_1, 0x00);
	mpuWriteReg(MPU_ACCEL_CONFIG, 0x10); // +/-8g full range
  uint8_t who = 0;
  if (mpuReadRegs(MPU_WHO_AM_I, &who, 1)) {
    Serial.print("MPU-6050 WHO_AM_I = 0x");
    Serial.println(who, HEX);
  } else {
    Serial.println("MPU-6050 not responding (check SDA/SCL wiring and address)");
  }
}

void startSafetyTask() {
	// Param: task function, task name, stack size, parameters, priority, task handle, core number
	// stack size = 4096 bytes, amount of RAM on ESP32
	// priority = 2 because the safety task must run before loop()
	// core number = 1 because the safety task runs on core 1 and ESP32 has 2 cores
  xTaskCreatePinnedToCore(safetyTask, "SafetyTask", 4096, nullptr, 2, nullptr, 1);
}

TelemetrySnapshot getTelemetrySnapshot(bool resetIntervalStats) {
  TelemetrySnapshot snap;
  portENTER_CRITICAL(&stateMutex);
  snap.state = currentState;
  snap.cause = tripCause;
  snap.accel.x = lastAx;
  snap.accel.y = lastAy;
  snap.accel.z = lastAz;
  snap.tiltDegree = currentTiltDegree;
  snap.vibRms = currentVibRms;
  snap.peakG = intervalPeakG;
  snap.servoAngle = currentServoAngle;
  snap.trips = totalTrips;
  snap.maxLoopUs = maxLoopUs;
  snap.sensorOk = mpuOk;
  snap.config = config;

  if (resetIntervalStats) {
    intervalPeakG = 0.0f;
    maxLoopUs     = 0;
  }
  portEXIT_CRITICAL(&stateMutex);
  return snap;
}

SafetyEvent consumePendingEvent() {
  SafetyEvent event;
	event.pending = false;

  portENTER_CRITICAL(&stateMutex);
	if (eventCount > 0) {
		event = eventQueue[eventHead];
		eventQueue[eventHead].pending = false;
		eventHead = (eventHead + 1) % EVENT_QUEUE_SIZE;
		eventCount--;
	}
  portEXIT_CRITICAL(&stateMutex);
	
  return event;
}

bool updateSafetyConfig(const SafetyConfig& newConfig) {
	// reasonable limits i believed
  if (newConfig.tiltLimitDegree < 5.0f || newConfig.tiltLimitDegree > 85.0f) return false;
  if (newConfig.tiltHoldMs < 100 || newConfig.tiltHoldMs > 10000) return false;
  if (newConfig.vibrationLimitG < 0.05f || newConfig.vibrationLimitG > 5.0f) return false;
  if (newConfig.vibrationWindows < 1 || newConfig.vibrationWindows > 30) return false;
  if (newConfig.impactLimitG < 0.2f || newConfig.impactLimitG > 16.0f) return false;
  if (newConfig.impactSamples < 1 || newConfig.impactSamples > 50) return false;
  if (newConfig.warnFraction < 0.3f || newConfig.warnFraction > 0.95f) return false;

  portENTER_CRITICAL(&stateMutex);
  config = newConfig;
  queueEventLocked("CONFIG", "UPDATED", 0.0f, 0.0f);
  portEXIT_CRITICAL(&stateMutex);
  return true;
}

void setServoAngleManual(int angle) {
  portENTER_CRITICAL(&stateMutex);
  writeServoAngle(angle, currentServoAngle);
  portEXIT_CRITICAL(&stateMutex);
}

const char* safetyStateToString(SafetyState s) {
  switch (s) {
    case NORMAL:  return "NORMAL";
    case WARNING: return "WARNING";
    case TRIPPED: return "TRIPPED";
    default:      return "UNKNOWN";
  }
}