/*
 * Orientation_Plotter.ino
 *
 * Teensy 4.1 + Adafruit BNO085 on Serial2 (UART).
 * Prints roll, pitch, yaw in degrees for the Arduino Serial Plotter
 * and for python/live_orientation.py.
 *
 * Wiring (UART mode):
 *   BNO085 P1  -> 3.3 V
 *   BNO085 SCL -> Teensy TX2 (pin 8)
 *   BNO085 SDA -> Teensy RX2 (pin 7)
 *   BNO085 GND -> Teensy GND
 *   BNO085 VIN -> 3.3 V
 *
 * Serial Plotter: 115200 baud.
 * Each line looks like:  roll:1.20,pitch:-3.40,yaw:10.00
 *
 * Game Rotation Vector (no magnetometer). Yaw can drift. Roll and pitch
 * stay usable next to the motors. Confirm the link first with
 * Orientation_Modes_Demo, then upload this sketch.
 */

#include <Adafruit_BNO08x.h>
#include <math.h>

#define BNO08X_RESET -1

constexpr uint32_t kReportIntervalUs = 10000;  // ~100 Hz from the sensor
constexpr uint32_t kPrintIntervalMs = 20;      // 50 Hz on USB

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

uint32_t lastPrintMs = 0;
uint32_t lastEventMs = 0;
uint32_t lastReenableMs = 0;
float latestW = 1.0f, latestX = 0.0f, latestY = 0.0f, latestZ = 0.0f;
bool haveSample = false;

void quaternionToEulerDeg(float w, float x, float y, float z,
                          float &roll, float &pitch, float &yaw) {
  float sinr_cosp = 2.0f * (w * x + y * z);
  float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  roll = atan2f(sinr_cosp, cosr_cosp) * (180.0f / PI);

  float sinp = 2.0f * (w * y - z * x);
  if (fabsf(sinp) >= 1.0f) {
    pitch = copysignf(90.0f, sinp);
  } else {
    pitch = asinf(sinp) * (180.0f / PI);
  }

  float siny_cosp = 2.0f * (w * z + x * y);
  float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  yaw = atan2f(siny_cosp, cosy_cosp) * (180.0f / PI);
}

bool enableGame() {
  if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, kReportIntervalUs)) {
    Serial.println("ERROR: Game RV enable failed.");
    return false;
  }
  haveSample = false;
  lastReenableMs = millis();
  lastEventMs = millis();
  return true;
}

void setup(void) {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {
    delay(10);
  }

  Serial.println("Orientation plotter — Game RV, 115200");
  Serial.println("Wiring: P1->3.3V, TX2(pin8)->SCL, RX2(pin7)<-SDA");
  delay(500);

  if (!bno08x.begin_UART(&Serial2)) {
    Serial.println("ERROR: Failed to find BNO08x over UART on Serial2.");
    while (1) {
      delay(10);
    }
  }
  Serial.println("BNO08x found on Serial2.");

  if (!enableGame()) {
    while (1) {
      delay(10);
    }
  }
  Serial.println("Streaming roll, pitch, yaw (deg).");
  lastPrintMs = millis();
}

void loop(void) {
  const uint32_t nowMs = millis();

  if (bno08x.wasReset()) {
    enableGame();
  }

  if ((nowMs - lastEventMs >= 2000) && (nowMs - lastReenableMs >= 1000)) {
    enableGame();
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      lastEventMs = nowMs;
      latestW = sensorValue.un.rotationVector.real;
      latestX = sensorValue.un.rotationVector.i;
      latestY = sensorValue.un.rotationVector.j;
      latestZ = sensorValue.un.rotationVector.k;
      haveSample = true;
    }
  }

  if (!haveSample || (nowMs - lastPrintMs < kPrintIntervalMs)) {
    return;
  }
  lastPrintMs = nowMs;

  float roll, pitch, yaw;
  quaternionToEulerDeg(latestW, latestX, latestY, latestZ, roll, pitch, yaw);
  Serial.printf("roll:%.2f,pitch:%.2f,yaw:%.2f\n", roll, pitch, yaw);
}
