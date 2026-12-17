// Teensy_3motor_IMU.ino
// Combined 3-motor RS05 CAN bridge + BNO085 tip IMU telemetry.
//
// USB host protocol (2 Mbaud), same sync byte as RS05 SerialCommunicator:
//   Host  -> Teensy: [0xAA][36 bytes = 3 x 12-byte motor CAN frames]
//   Teensy -> host:  [0xAA][36 bytes motor replies][16 bytes quaternion w,x,y,z float32 LE]
//                    [vrx uint16][vry uint16][sw uint8]
// Joystick (powered from 3.3 V, not 5 V): VRX pin 14, VRY pin 15, SW pin 9.
//
// Motors (CAN1 @ 1 Mbps): 0x01, 0x02, 0x03
//
// BNO085 UART (Serial2, P1 -> 3.3V):
//   Teensy TX2 (pin 8) -> BNO085 SCL
//   Teensy RX2 (pin 7) -> BNO085 SDA

#include <FlexCAN_T4.h>
#include <Adafruit_BNO08x.h>
#include <string.h>

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> Can1;

const uint8_t syncByte = 0xAA;
const uint8_t MotorResponseID = 0x2;
const uint32_t host_id = 0xFD;

const uint16_t numMotors = 3;
const byte motorIds[numMotors] = {0x01, 0x02, 0x03};
const byte Can1_Ids[numMotors] = {0x01, 0x02, 0x03};

const uint16_t FrameSize = 12;
const uint16_t expectedBytes = FrameSize * numMotors;  // 36
const uint16_t quaternionBytes = 16;
const uint16_t joystickBytes = 6;  // 0xA5, uint16 vrx, uint16 vry, uint8 sw
const uint8_t joyMarker = 0xA5;
const int joyVrxPin = 14;
const int joyVryPin = 15;
const int joySwPin = 9;

byte DataBytes[expectedBytes];
byte ReplyBytes[expectedBytes];

CAN_message_t rxmsg;
bool MotorRepliesRecieved[numMotors];

#define BNO08X_RESET -1
Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;
volatile bool quaternionValid = false;
float latestQuaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};

void sendCANMessage(uint32_t id, byte *data);
void canSniff(const CAN_message_t &msg);
void setImuReports(void);
void updateQuaternion(void);
void writeTelemetry(void);

void setup() {
  Serial.begin(2000000);
  while (!Serial)
    ;
  Serial.setTimeout(5);
  pinMode(joySwPin, INPUT_PULLUP);

  for (size_t i = 0; i < expectedBytes; ++i) {
    DataBytes[i] = 0x00;
    ReplyBytes[i] = 0x00;
  }
  for (size_t i = 0; i < numMotors; ++i) {
    MotorRepliesRecieved[i] = false;
  }

  // IMU first so Serial2 is claimed before the control loop starts.
  if (!bno08x.begin_UART(&Serial2)) {
    // Continue without IMU — replies will keep identity quaternion.
  } else {
    setImuReports();
  }

  Can1.begin();
  Can1.setBaudRate(1000000);
  Can1.setMaxMB(32);
  Can1.enableFIFO();
  Can1.enableFIFOInterrupt();
  Can1.onReceive(canSniff);
  delay(100);

  while (Can1.read(rxmsg)) {
    delay(1);
  }
}

void setImuReports(void) {
  // Absolute rotation vector @ 400 Hz.
  bno08x.enableReport(SH2_ROTATION_VECTOR, 2500);
}

void updateQuaternion(void) {
  if (bno08x.wasReset()) {
    setImuReports();
  }
  if (!bno08x.getSensorEvent(&sensorValue)) {
    return;
  }
  if (sensorValue.sensorId != SH2_ROTATION_VECTOR) {
    return;
  }
  latestQuaternion[0] = sensorValue.un.rotationVector.real;
  latestQuaternion[1] = sensorValue.un.rotationVector.i;
  latestQuaternion[2] = sensorValue.un.rotationVector.j;
  latestQuaternion[3] = sensorValue.un.rotationVector.k;
  quaternionValid = true;
}

void loop() {
  Can1.events();
  updateQuaternion();

  while (Serial.available()) {
    int b = Serial.read();
    if (b < 0) {
      break;
    }

    if ((uint8_t)b != syncByte) {
      continue;
    }

    size_t n = Serial.readBytes(DataBytes, expectedBytes);
    if (n != expectedBytes) {
      continue;
    }

    if (DataBytes[0] != 0x00) {
      for (uint16_t i = 0; i < numMotors; ++i) {
        uint8_t *parsed = &DataBytes[i * FrameSize];
        uint32_t extId = extractExtId(parsed);
        uint8_t *payload = parsed + 4;
        sendCANMessage(extId, payload);
        delayMicroseconds(1);
        Can1.events();
      }
    } else {
      // All-zero frame: do not transmit on CAN. Reply with the IMU quaternion
      // so the PCC view can run while the motors stay uncommanded.
      writeTelemetry();
    }
    break;
  }

  noInterrupts();
  bool all_Motors_replied = true;
  for (size_t i = 0; i < numMotors; i++) {
    if (!MotorRepliesRecieved[i]) {
      all_Motors_replied = false;
      break;
    }
  }
  interrupts();

  if (all_Motors_replied) {
    uint8_t joy[6];
    uint16_t vrx = (uint16_t)analogRead(joyVrxPin);
    uint16_t vry = (uint16_t)analogRead(joyVryPin);
    joy[0] = joyMarker;
    memcpy(joy + 1, &vrx, 2);
    memcpy(joy + 3, &vry, 2);
    joy[5] = (uint8_t)digitalRead(joySwPin);
    noInterrupts();
    Serial.write(syncByte);
    Serial.write(ReplyBytes, expectedBytes);
    Serial.write((uint8_t *)latestQuaternion, quaternionBytes);
    Serial.write(joy, sizeof(joy));
    for (size_t i = 0; i < numMotors; ++i) {
      MotorRepliesRecieved[i] = false;
    }
    interrupts();
  }
}

static inline bool sendCANBlocking(const CAN_message_t &msg, uint32_t timeout_us = 2000) {
  uint32_t start = micros();
  uint8_t motorID = (uint8_t)((msg.id >> 0) & 0xFF);

  if (elementOf(Can1_Ids, motorID, sizeof(Can1_Ids))) {
    while (!Can1.write(msg)) {
      Can1.events();
      if ((micros() - start) > timeout_us) {
        return false;
      }
    }
  }
  return true;
}

bool elementOf(const byte *list, byte element, uint16_t listLength) {
  for (uint16_t i = 0; i < listLength; i++) {
    if (list[i] == element) {
      return true;
    }
  }
  return false;
}

void sendCANMessage(uint32_t id, byte *data) {
  CAN_message_t msg;
  msg.flags.extended = 1;
  msg.id = id & 0x1FFFFFFF;
  msg.len = 8;
  for (int i = 0; i < 8; i++) {
    msg.buf[i] = data[i];
  }
  (void)sendCANBlocking(msg);
}

void writeTelemetry(void) {
  uint8_t joy[6];
  uint16_t vrx = (uint16_t)analogRead(joyVrxPin);
  uint16_t vry = (uint16_t)analogRead(joyVryPin);
  joy[0] = joyMarker;
  memcpy(joy + 1, &vrx, 2);
  memcpy(joy + 3, &vry, 2);
  joy[5] = (uint8_t)digitalRead(joySwPin);
  Serial.write(syncByte);
  Serial.write(ReplyBytes, expectedBytes);
  Serial.write((uint8_t *)latestQuaternion, quaternionBytes);
  Serial.write(joy, sizeof(joy));
}

static inline uint32_t extractExtId(const uint8_t *b) {
  return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | ((uint32_t)b[3] << 0);
}

void canSniff(const CAN_message_t &msg) {
  uint32_t id = msg.id;

  if ((uint8_t)((id >> 24) & 0xFF) != MotorResponseID) {
    return;
  }

  byte motorID = (uint8_t)((id >> 8) & 0xFF);
  int index = -1;
  for (uint16_t i = 0; i < numMotors; i++) {
    if (motorID == motorIds[i]) {
      index = i;
      break;
    }
  }
  if (index < 0) {
    return;
  }

  const int OFFSET_CMD = 0;
  const int OFFSET_ID = 1;
  const int OFFSET_FLOAT = 2;
  const int OFFSET_REMAIN = 6;

  ReplyBytes[index * FrameSize + OFFSET_CMD] = (uint8_t)((id >> 24) & 0xFF);
  ReplyBytes[index * FrameSize + OFFSET_ID] = (uint8_t)((id >> 8) & 0xFF);

  uint8_t tempResponseData[8] = {0};
  for (uint8_t i = 0; i < 8; i++) {
    tempResponseData[i] = (i < msg.len) ? msg.buf[i] : 0x00;
  }

  uint16_t raw = ((uint16_t)tempResponseData[0] << 8) | tempResponseData[1];
  float angle = ((float)raw / 65535.0f) * (8.0f * PI) - 4.0f * PI;

  uint8_t AngleBytes[4];
  memcpy(AngleBytes, &angle, sizeof(float));
  for (uint8_t b = 0; b < 4; b++) {
    ReplyBytes[index * FrameSize + OFFSET_FLOAT + b] = AngleBytes[b];
  }
  for (uint8_t b = 0; b < 6; b++) {
    ReplyBytes[index * FrameSize + OFFSET_REMAIN + b] = tempResponseData[2 + b];
  }

  MotorRepliesRecieved[index] = true;
}
