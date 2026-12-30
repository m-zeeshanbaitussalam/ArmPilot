/*
 * ArmPilot Firmware v2.0 — Arduino Uno + PCA9685 6-DOF Robotic Arm
 *
 * Implements the full plain-text serial protocol (115200 baud, newline-terminated):
 *   S<ch>:<angle>       Move one servo (0..5) smoothly to <angle>
 *   A <a0> ... <a5>     Move all six servos smoothly
 *   V<speed>            Set degrees per 20 ms step (0.5 .. 10.0)
 *   H                   Move all servos to home position
 *   ?                   Print current angles: ANGLES <a0> <a1> <a2> <a3> <a4> <a5>
 *   STOP                Freeze all targets at current positions
 *
 * Requires: Adafruit PWM Servo Driver Library
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

static const uint8_t NUM_SERVOS = 6;
static const uint8_t PCA_ADDR = 0x40;
static const uint16_t SERVO_MIN_US = 500;
static const uint16_t SERVO_MAX_US = 2500;
static const uint16_t STEP_INTERVAL_MS = 20;

const float ANGLE_MIN[NUM_SERVOS] = {0, 15, 0, 0, 0, 10};
const float ANGLE_MAX[NUM_SERVOS] = {180, 165, 180, 180, 180, 90};
const float HOME_ANGLES[NUM_SERVOS] = {90, 90, 90, 90, 90, 50};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

float currentDeg[NUM_SERVOS];
float targetDeg[NUM_SERVOS];
float stepSpeed = 2.0f;          // degrees per 20 ms step
unsigned long lastStepMs = 0;
bool pcaReady = false;
String rxBuf;

uint16_t degToPulse(float deg) {
  float clamped = constrain(deg, 0.0f, 180.0f);
  return (uint16_t)(SERVO_MIN_US + (clamped / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
}

void writeServo(uint8_t ch, float deg) {
  if (!pcaReady || ch >= NUM_SERVOS) return;
  pwm.writeMicroseconds(ch, degToPulse(deg));
}

void printAngles() {
  Serial.print(F("ANGLES"));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.print(' ');
    Serial.print((int)round(currentDeg[i]));
  }
  Serial.println();
}

void goHome() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    targetDeg[i] = HOME_ANGLES[i];
  }
  Serial.println(F("OK HOME"));
}

void emergencyStop() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    targetDeg[i] = currentDeg[i];
  }
  Serial.println(F("OK STOP"));
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "H" || cmd == "h") {
    goHome();
    return;
  }
  if (cmd == "?") {
    printAngles();
    return;
  }
  if (cmd.equalsIgnoreCase("STOP")) {
    emergencyStop();
    return;
  }
  if (cmd[0] == 'V' || cmd[0] == 'v') {
    float v = cmd.substring(1).toFloat();
    if (v >= 0.5f && v <= 10.0f) {
      stepSpeed = v;
      Serial.print(F("OK V"));
      Serial.println(stepSpeed, 1);
    } else {
      Serial.println(F("ERR speed must be 0.5-10"));
    }
    return;
  }
  if (cmd[0] == 'S' || cmd[0] == 's') {
    int colon = cmd.indexOf(':');
    if (colon < 2) {
      Serial.println(F("ERR format S<ch>:<angle>"));
      return;
    }
    int ch = cmd.substring(1, colon).toInt();
    float ang = cmd.substring(colon + 1).toFloat();
    if (ch < 0 || ch >= NUM_SERVOS) {
      Serial.println(F("ERR bad channel"));
      return;
    }
    targetDeg[ch] = constrain(ang, ANGLE_MIN[ch], ANGLE_MAX[ch]);
    Serial.print(F("OK S"));
    Serial.print(ch);
    Serial.print(':');
    Serial.println((int)round(targetDeg[ch]));
    return;
  }
  if (cmd[0] == 'A' || cmd[0] == 'a') {
    float vals[NUM_SERVOS];
    int idx = 1;
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      while (idx < (int)cmd.length() && cmd[idx] == ' ') idx++;
      int next = cmd.indexOf(' ', idx);
      String tok = (next == -1) ? cmd.substring(idx) : cmd.substring(idx, next);
      if (tok.length() == 0) {
        Serial.println(F("ERR need 6 angles"));
        return;
      }
      vals[i] = constrain(tok.toFloat(), ANGLE_MIN[i], ANGLE_MAX[i]);
      idx = (next == -1) ? cmd.length() : next + 1;
    }
    for (uint8_t i = 0; i < NUM_SERVOS; i++) targetDeg[i] = vals[i];
    Serial.println(F("OK A"));
    return;
  }
  Serial.print(F("ERR unknown: "));
  Serial.println(cmd);
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("BOOT: Arduino started"));

  Wire.begin();
  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() != 0) {
    pcaReady = false;
    Serial.println(F("PCA9685 NOT found at 0x40"));
    return;
  }

  pcaReady = true;
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    currentDeg[i] = HOME_ANGLES[i];
    targetDeg[i] = HOME_ANGLES[i];
    writeServo(i, currentDeg[i]);
  }

  Serial.println(F("PCA9685 found"));
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxBuf.length() > 0) {
        handleCommand(rxBuf);
        rxBuf = "";
      }
    } else if (rxBuf.length() < 64) {
      rxBuf += c;
    }
  }

  unsigned long now = millis();
  if (pcaReady && now - lastStepMs >= STEP_INTERVAL_MS) {
    lastStepMs = now;
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      float diff = targetDeg[i] - currentDeg[i];
      if (abs(diff) <= stepSpeed) {
        if (currentDeg[i] != targetDeg[i]) {
          currentDeg[i] = targetDeg[i];
          writeServo(i, currentDeg[i]);
        }
      } else {
        currentDeg[i] += (diff > 0) ? stepSpeed : -stepSpeed;
        writeServo(i, currentDeg[i]);
      }
    }
  }
}
