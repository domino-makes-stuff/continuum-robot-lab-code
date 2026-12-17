/*
 * BNO085_UART_Calibration.ino
 *
 * Calibrate one Adafruit BNO085 over UART (Serial2) on Teensy 4.1, then save
 * Dynamic Calibration Data (DCD) to the sensor's flash.
 *
 * Reports enabled (keep this minimal — too many reports can reset the module):
 *   SH2_ROTATION_VECTOR          -> ROT accuracy (fused absolute orientation)
 *   SH2_MAGNETIC_FIELD_CALIBRATED -> MAG accuracy (usually the limiting sensor)
 *
 * Accuracy codes: 0=unreliable, 1=low, 2=medium, 3=high
 *
 * Wiring (UART mode):
 *   BNO085 P1  -> 3.3 V
 *   BNO085 SCL -> Teensy TX2 (pin 8)
 *   BNO085 SDA -> Teensy RX2 (pin 7)
 *   BNO085 GND -> Teensy GND
 *   BNO085 VIN -> 3.3 V or 5 V (Adafruit breakout)
 *
 * Serial Monitor: 115200 baud. Send 's' to save DCD when MAG and ROT are >= 2.
 *
 * See USAGE.md in this folder.
 */

#include <Adafruit_BNO08x.h>
#include <sh2.h>

#define BNO08X_RESET -1

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

uint8_t magneticAccuracy = 0;
uint8_t rotationAccuracy = 0;
uint32_t lastPrintMs = 0;

void setReports(void) {
  bno08x.enableReport(SH2_ROTATION_VECTOR, 20000);            // 50 Hz
  bno08x.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, 20000);  // 50 Hz
}

void printInstructions(void) {
  Serial.println();
  Serial.println("Dynamic accel/gyro/mag calibration enabled.");
  Serial.println();
  Serial.println("Calibration procedure:");
  Serial.println("  1. Keep the IMU completely still for 5-10 seconds (gyro).");
  Serial.println("  2. Hold each of its six faces upward for 3-5 seconds (accel).");
  Serial.println("  3. Slowly rotate about roll, pitch, and yaw (~180 deg and back,");
  Serial.println("     about 2 s per turn).");
  Serial.println("  4. Perform several slow, broad figure-eight motions (mag).");
  Serial.println("  5. Repeat until MAG and ROT are >= 2 (3 is best) and stay there");
  Serial.println("     for at least 10 seconds.");
  Serial.println("  6. Send 's' to save DCD, then wait for success before power-off.");
  Serial.println();
  Serial.println("Accuracy: 0=unreliable  1=low  2=medium  3=high");
  Serial.println();
}

void setup(void) {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {
    delay(10);
  }

  Serial.println("=================================================");
  Serial.println(" BNO085 calibration (UART on Teensy 4.1 Serial2) ");
  Serial.println("=================================================");

  if (!bno08x.begin_UART(&Serial2)) {
    Serial.println("ERROR: Failed to find BNO08x over UART on Serial2.");
    Serial.println("Check: P1->3.3V, TX2(pin8)->SCL, RX2(pin7)<-SDA, GND, power.");
    while (1) {
      delay(10);
    }
  }
  Serial.println("BNO08x found on Serial2.");

  setReports();

  // Prime Adafruit's event pointer, then enable dynamic calibration.
  bno08x.getSensorEvent(&sensorValue);
  if (sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG) != SH2_OK) {
    Serial.println("Warning: could not enable dynamic calibration.");
  }
  bno08x.wasReset();  // discard init reset flag

  printInstructions();
}

void loop(void) {
  if (bno08x.wasReset()) {
    Serial.println("Sensor reset — re-enabling reports.");
    setReports();
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_ROTATION_VECTOR) {
      rotationAccuracy = sensorValue.status;
    } else if (sensorValue.sensorId == SH2_MAGNETIC_FIELD_CALIBRATED) {
      magneticAccuracy = sensorValue.status;
    }
  }

  if (millis() - lastPrintMs >= 500) {
    lastPrintMs = millis();
    Serial.print("MAG=");
    Serial.print(magneticAccuracy);
    Serial.print("  ROT=");
    Serial.print(rotationAccuracy);
    if (magneticAccuracy >= 2 && rotationAccuracy >= 2) {
      Serial.print("  READY TO SAVE (send 's')");
    }
    Serial.println();
  }

  if (Serial.available()) {
    char command = Serial.read();
    if (command == 's' || command == 'S') {
      if (magneticAccuracy < 2 || rotationAccuracy < 2) {
        Serial.println("Not saved: continue until MAG and ROT are both >= 2.");
      } else if (sh2_saveDcdNow() == SH2_OK) {
        Serial.println("DCD saved successfully. Wait 1 second before power-off.");
        delay(1000);
      } else {
        Serial.println("DCD save failed.");
      }
    }
  }
}
