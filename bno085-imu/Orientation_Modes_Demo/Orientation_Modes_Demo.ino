/*
 * Orientation_Modes_Demo.ino
 *
 * Teensy 4.1 + Adafruit BNO085 on Serial2 (UART).
 * Stream orientation and switch fusion modes from the Serial Monitor.
 *
 * Modes (send the digit + Enter):
 *   1  Absolute Rotation Vector      (accel+gyro+mag, north-referenced yaw)
 *   2  Game Rotation Vector          (accel+gyro, no mag — yaw can drift)
 *   3  Geomagnetic Rotation Vector   (accel+mag, slower / mag-heavy)
 *   4  AR/VR Stabilized RV           (stabilized absolute)
 *   5  AR/VR Stabilized Game RV      (stabilized game)
 *   h  Print this help again
 *
 * Wiring (UART mode):
 *   BNO085 P1  -> 3.3 V
 *   BNO085 SCL -> Teensy TX2 (pin 8)
 *   BNO085 SDA -> Teensy RX2 (pin 7)
 *   BNO085 GND -> Teensy GND
 *   BNO085 VIN -> 3.3 V or 5 V (Adafruit breakout)
 *
 * Serial Monitor: 115200 baud. See USAGE.md.
 */

#include <Adafruit_BNO08x.h>
#include <math.h>

#define BNO08X_RESET -1

constexpr uint32_t kReportIntervalUs = 10000;  // ~100 Hz request
constexpr uint32_t kPrintIntervalMs = 50;      // 20 Hz USB print

struct ModeInfo {
  sh2_SensorId_t id;
  const char *key;   // Serial command character as string for printing
  const char *name;
  const char *blurb;
};

// Index matches the Serial digit '1'..'5'
const ModeInfo kModes[] = {
    {SH2_ROTATION_VECTOR, "1", "Absolute RV",
     "accel+gyro+mag; absolute yaw (needs healthy mag)"},
    {SH2_GAME_ROTATION_VECTOR, "2", "Game RV",
     "accel+gyro only; smooth, but yaw drifts over time"},
    {SH2_GEOMAGNETIC_ROTATION_VECTOR, "3", "Geomagnetic RV",
     "accel+mag; more mag-dependent, lower dynamic response"},
    {SH2_ARVR_STABILIZED_RV, "4", "AR/VR Stabilized Absolute RV",
     "stabilized absolute rotation vector"},
    {SH2_ARVR_STABILIZED_GRV, "5", "AR/VR Stabilized Game RV",
     "stabilized game rotation vector (no mag)"},
};

constexpr int kNumModes = sizeof(kModes) / sizeof(kModes[0]);

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

int currentMode = 0;  // index into kModes; default Absolute RV
uint32_t lastPrintMs = 0;
uint32_t lastEventMs = 0;
uint32_t lastReenableMs = 0;
uint32_t frameCount = 0;
uint32_t fpsTimerMs = 0;
float currentHz = 0.0f;

float latestW = 1.0f, latestX = 0.0f, latestY = 0.0f, latestZ = 0.0f;
uint8_t latestStatus = 0;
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

void printHelp(void) {
  Serial.println();
  Serial.println("Mode commands (type digit + Enter):");
  for (int i = 0; i < kNumModes; ++i) {
    Serial.printf("  %s  %-32s  %s\n", kModes[i].key, kModes[i].name, kModes[i].blurb);
  }
  Serial.println("  h  Show this help");
  Serial.println();
}

bool enableMode(int modeIndex) {
  if (modeIndex < 0 || modeIndex >= kNumModes) {
    return false;
  }

  // Disable previous report (interval 0) when switching away from it.
  if (modeIndex != currentMode) {
    bno08x.enableReport(kModes[currentMode].id, 0);
    delay(30);
  }

  if (!bno08x.enableReport(kModes[modeIndex].id, kReportIntervalUs)) {
    Serial.printf("ERROR: enableReport(%s) failed.\n", kModes[modeIndex].name);
    return false;
  }

  currentMode = modeIndex;
  haveSample = false;
  frameCount = 0;
  currentHz = 0.0f;
  fpsTimerMs = millis();
  lastReenableMs = millis();
  lastEventMs = millis();

  Serial.printf(">>> Mode: %s  (%s)\n", kModes[currentMode].name, kModes[currentMode].blurb);
  return true;
}

void extractQuaternion(const sh2_SensorValue_t &sv, float &w, float &x, float &y, float &z) {
  // Rotation-vector family reports share the same quaternion layout in the union.
  switch (sv.sensorId) {
    case SH2_ROTATION_VECTOR:
    case SH2_GAME_ROTATION_VECTOR:
    case SH2_ARVR_STABILIZED_RV:
    case SH2_ARVR_STABILIZED_GRV:
      w = sv.un.rotationVector.real;
      x = sv.un.rotationVector.i;
      y = sv.un.rotationVector.j;
      z = sv.un.rotationVector.k;
      break;
    case SH2_GEOMAGNETIC_ROTATION_VECTOR:
      w = sv.un.geoMagRotationVector.real;
      x = sv.un.geoMagRotationVector.i;
      y = sv.un.geoMagRotationVector.j;
      z = sv.un.geoMagRotationVector.k;
      break;
    default:
      break;
  }
}

void setup(void) {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {
    delay(10);
  }

  Serial.println("=================================================");
  Serial.println(" Orientation modes demo (BNO085 UART Serial2)    ");
  Serial.println("=================================================");
  Serial.println("Wiring: P1->3.3V, TX2(pin8)->SCL, RX2(pin7)<-SDA");
  Serial.println();

  delay(500);

  if (!bno08x.begin_UART(&Serial2)) {
    Serial.println("ERROR: Failed to find BNO08x over UART on Serial2.");
    Serial.println("Check: P1->3.3V, TX/RX direction, GND, power.");
    while (1) {
      delay(10);
    }
  }
  Serial.println("BNO08x found on Serial2.");

  printHelp();

  if (!enableMode(0)) {  // default Absolute RV
    while (1) {
      delay(10);
    }
  }

  Serial.println("status: 0=unreliable 1=low 2=medium 3=high");
  Serial.println();

  lastPrintMs = millis();
}

void loop(void) {
  const uint32_t nowMs = millis();

  // Serial commands for mode switching
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'h' || c == 'H' || c == '?') {
      printHelp();
    } else if (c >= '1' && c <= '5') {
      int idx = c - '1';
      enableMode(idx);
    }
  }

  if (bno08x.wasReset()) {
    Serial.println("Sensor reset — re-enabling current mode.");
    enableMode(currentMode);
  }

  if ((nowMs - lastEventMs >= 2000) && (nowMs - lastReenableMs >= 1000)) {
    Serial.println("Telemetry stale — re-enabling report...");
    enableMode(currentMode);
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == kModes[currentMode].id) {
      lastEventMs = nowMs;
      frameCount++;
      extractQuaternion(sensorValue, latestW, latestX, latestY, latestZ);
      latestStatus = sensorValue.status;
      haveSample = true;

      if (nowMs - fpsTimerMs >= 1000) {
        currentHz = (frameCount * 1000.0f) / (nowMs - fpsTimerMs);
        frameCount = 0;
        fpsTimerMs = nowMs;
      }
    }
  }

  if (nowMs - lastPrintMs >= kPrintIntervalMs) {
    lastPrintMs = nowMs;
    if (!haveSample) {
      return;
    }

    float roll, pitch, yaw;
    quaternionToEulerDeg(latestW, latestX, latestY, latestZ, roll, pitch, yaw);

    Serial.printf(
        "[%s] quat w=%+7.4f x=%+7.4f y=%+7.4f z=%+7.4f | "
        "R=%+6.1f P=%+6.1f Y=%+6.1f deg | status=%u | ~%.0f Hz\n",
        kModes[currentMode].name,
        latestW, latestX, latestY, latestZ,
        roll, pitch, yaw,
        latestStatus, currentHz);
  }
}
