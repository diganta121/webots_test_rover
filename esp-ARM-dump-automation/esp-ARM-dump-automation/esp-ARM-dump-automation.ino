#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "Adafruit_VL53L0X.h"

// --- CONFIGURATION ---
#define PCA_ADDR 0x40
#define MOTOR_PIN 12        // Pin for the continuous DC motor
#define DUMP_SERVO_CH 6     // PCA9685 Channel for the dump mechanism
#define TOF_THRESHOLD 100   // Distance in mm to stop scooping
#define TOF_HOLD_TIME 2000  // Object must be present for 2 seconds

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);
Adafruit_VL53L0X lox = Adafruit_VL53L0X();

// --- SERVO SETTINGS ---
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
int currentAngles[3] = {90, 90, 90}; // State tracking for smoothing

const int EXCAVATION_STEPS = 4;
const int servo_angles[EXCAVATION_STEPS][3] = {
  {90,  45,  160}, // Step 1: Reach
  {120, 30,  160}, // Step 2: Dig
  {130, 60,  40},  // Step 3: Scoop
  {90,  90,  40}   // Step 4: Lift/Return
};

// --- HELPERS ---
uint16_t usToPwmTicks(unsigned int microseconds) {
  return (uint16_t)((((uint32_t)microseconds) * 4096) / 20000);
}

void setServoAngle(int channel, int angle) {
  angle = constrain(angle, 0, 180);
  int pulse_us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  pwm.setPWM(channel, 0, usToPwmTicks(pulse_us));
}

void updateArmPositions(int a0, int a1, int a2) {
  // Pair 0: Base
  setServoAngle(0, a0); setServoAngle(3, 180 - a0);
  // Pair 1: Middle
  setServoAngle(1, a1); setServoAngle(4, 180 - a1);
  // Pair 2: Scoop
  setServoAngle(2, a2); setServoAngle(5, 180 - a2);
}

// --- SMOOTHING ENGINE ---
void moveArmSmooth(int t0, int t1, int t2, int stepDelay) {
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < 3; i++) {
      int target = (i == 0) ? t0 : (i == 1) ? t1 : t2;
      if (currentAngles[i] != target) {
        currentAngles[i] += (target > currentAngles[i]) ? 1 : -1;
        moving = true;
      }
    }
    updateArmPositions(currentAngles[0], currentAngles[1], currentAngles[2]);
    delay(stepDelay); 
  }
}

// --- TOF SENSOR CHECK ---
bool isFull() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false); 

  if (measure.RangeStatus != 4) { // Phase failures etc.
    if (measure.RangeMilliMeter < TOF_THRESHOLD) {
      unsigned long start = millis();
      // Confirm the sensor stays "blocked" for the hold time
      while (millis() - start < TOF_HOLD_TIME) {
        lox.rangingTest(&measure, false);
        if (measure.RangeMilliMeter >= TOF_THRESHOLD) return false; 
        delay(50);
      }
      return true; // Threshold held for long enough
    }
  }
  return false;
}

// --- ACTIONS ---
void runDumpSequence() {
  Serial.println("Action: Dumping...");
  setServoAngle(DUMP_SERVO_CH, 160); // Raise dump servo
  digitalWrite(MOTOR_PIN, HIGH);     // Enable motor
  delay(4000);                       // Run for 4 seconds
  digitalWrite(MOTOR_PIN, LOW);      // Disable motor
  setServoAngle(DUMP_SERVO_CH, 20);  // Lower dump servo
  Serial.println("Dump Finished.");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  pinMode(MOTOR_PIN, OUTPUT);
  
  pwm.begin();
  pwm.setPWMFreq(50);
  
  // Start at neutral
  updateArmPositions(90, 90, 90);
  setServoAngle(DUMP_SERVO_CH, 20);

  Serial.println("Initializing TOF...");
  if (!lox.begin()) {
    Serial.println(F("Failed to boot VL53L0X"));
    while(1);
  }
  Serial.println("Ready. Commands: 's' = Start Scoop Loop, 'd' = Dump Once");
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    
    if (cmd == 's') {
      Serial.println("Starting Scoop Loop. Checking TOF...");
      while (!isFull()) {
        for (int i = 0; i < EXCAVATION_STEPS; i++) {
          moveArmSmooth(servo_angles[i][0], servo_angles[i][1], servo_angles[i][2], 20);
          if (Serial.available() && Serial.read() == 'x') goto stop_loop; // Emergency stop
        }
      }
      stop_loop:
      Serial.println("Loop stopped: Sensor triggered or manual override.");
    }
    
    if (cmd == 'd') {
      runDumpSequence();
    }
  }
}