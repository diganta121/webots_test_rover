#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

// --- MOTOR PINS ---
#define LF_PWM 22
#define LF_DIR 23
#define LR_PWM 24
#define LR_DIR 25
#define RF_PWM 26
#define RF_DIR 27
#define RR_PWM 28
#define RR_DIR 29

// --- RC PINS ---
#define CH1_PIN 10  // Steer
#define CH2_PIN 11  // Throttle
#define CH5_PIN 12  // Mode Switch
#define CH6_PIN 13  // Action

const int CH5_TRIGGER_RC = 1500;
const int IMU_POLL_RATE = 50;
const unsigned long SAFETY_TIMEOUT = 1000;

unsigned long lastLaptopCmd = 0;
unsigned long debugStartTime = 0;
bool debugActive = false;

Adafruit_BNO055 bno = Adafruit_BNO055(55);

void driveMotors(int left, int right);
void parseLaptopMotors(String cmd);

void setup() {
  Serial.begin(115200);

  pinMode(LF_PWM, OUTPUT); pinMode(LF_DIR, OUTPUT);
  pinMode(LR_PWM, OUTPUT); pinMode(LR_DIR, OUTPUT);
  pinMode(RF_PWM, OUTPUT); pinMode(RF_DIR, OUTPUT);
  pinMode(RR_PWM, OUTPUT); pinMode(RR_DIR, OUTPUT);

  driveMotors(0, 0);

  if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("IMU_ERROR");
  }
}

void loop() {
  // Read raw pulses (Timeout 25ms)
  int ch1 = pulseIn(CH1_PIN, HIGH, 25000);
  int ch2 = pulseIn(CH2_PIN, HIGH, 25000);
  int ch5 = pulseIn(CH5_PIN, HIGH, 25000);
  int ch6 = pulseIn(CH6_PIN, HIGH, 25000);

  // -------- SERIAL COMMANDS --------
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd == "IDENT?") {
      Serial.println("ID:MOTOR");
    }
    else if (cmd == "debug") {
      Serial.println(">>> DEBUG MODE ACTIVE FOR 10 SECONDS <<<");
      debugStartTime = millis();
      debugActive = true;
    }
    else if (cmd.startsWith("M,")) {
      parseLaptopMotors(cmd);
      lastLaptopCmd = millis();
    }
  }

  // -------- DEBUG PRINTING --------
  if (debugActive) {
    if (millis() - debugStartTime < 10000) {
      static unsigned long lastPrint = 0;
      if (millis() - lastPrint > 200) { // Print every 200ms
        Serial.print("DEBUG RAW -> CH1(S):"); Serial.print(ch1);
        Serial.print(" | CH2(T):"); Serial.print(ch2);
        Serial.print(" | CH5(M):"); Serial.print(ch5);
        Serial.print(" | CH6(A):"); Serial.println(ch6);
        lastPrint = millis();
      }
    } else {
      Serial.println(">>> DEBUG MODE EXPIRED <<<");
      debugActive = false;
    }
  }

  // -------- NORMAL DRIVE LOGIC --------
  bool hasValidRC = (ch1 > 800 && ch2 > 800 && ch5 > 800);

  if (hasValidRC && ch5 > CH5_TRIGGER_RC) {
    // MANUAL MODE
    int throttle = map(constrain(ch2, 1000, 2000), 1000, 2000, -255, 255);
    int steer    = map(constrain(ch1, 1000, 2000), 1000, 2000, -150, 150);
    driveMotors(throttle + steer, throttle - steer);
  } 
  else if (ch5 < CH5_TRIGGER_RC && ch5 > 500) {
    // AUTONOMY MODE
    if (millis() - lastLaptopCmd > SAFETY_TIMEOUT) {
      driveMotors(0, 0);
    }
  } 
  else {
    // FAILSAFE
    driveMotors(0, 0);
  }

  // -------- IMU STREAM --------
  static unsigned long lastIMU = 0;
  if ((millis() - lastIMU > IMU_POLL_RATE) && not debugActive) {
    sensors_event_t event;
    bno.getEvent(&event);
    Serial.print("H:");
    Serial.print(event.orientation.x * DEG_TO_RAD, 4); Serial.print(",");
    Serial.print(event.orientation.y * DEG_TO_RAD, 4); Serial.print(",");
    Serial.println(event.orientation.z * DEG_TO_RAD, 4);
    lastIMU = millis();
  }
}

void parseLaptopMotors(String cmd) {
  int c1 = cmd.indexOf(',');
  int c2 = cmd.indexOf(',', c1 + 1);
  if (c1 != -1 && c2 != -1) {
    int left  = cmd.substring(c1 + 1, c2).toInt();
    int right = cmd.substring(c2 + 1).toInt();
    driveMotors(left, right);
  }
}

void driveMotors(int left, int right) {
  left  = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  digitalWrite(LF_DIR, left >= 0); digitalWrite(LR_DIR, left >= 0);
  analogWrite(LF_PWM, abs(left)); analogWrite(LR_PWM, abs(left));
  digitalWrite(RF_DIR, right >= 0); digitalWrite(RR_DIR, right >= 0);
  analogWrite(RF_PWM, abs(right)); analogWrite(RR_PWM, abs(right));
}