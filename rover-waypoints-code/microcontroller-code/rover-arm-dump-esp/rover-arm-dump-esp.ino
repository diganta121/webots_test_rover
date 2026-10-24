#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// --- CONFIGURATION ---
#define PCA_ADDR 0x40
#define MOTOR_PIN 12        // Pin for the continuous DC motor
#define DUMP_SERVO_CH 6     // PCA9685 Channel for the dump mechanism

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

// --- SERVO SETTINGS ---
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
int currentAngles[3] = {90, 90, 90}; // State tracking for smoothing

const int EXCAVATION_LOOPS = 5;
const int EXCAVATION_STEPS = 10;
const int servo_angles[EXCAVATION_STEPS][3] = {
  {163, 137, 180},
  {163,  39,   0},
  {27,   0,   0},
  {0,   0,   0},
  {0,   0,  95},
  {0,  50,  42},
  {89,  50,   0},
  {153,   0,   0},
  {149,   0, 129},
  {157, 129, 180}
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
  // Pair 0: Base (Servo 0 and inverted Servo 3)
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

void performExcavate() {
  Serial.println("Starting excavation Loop");
  for (int loop = 0; loop < EXCAVATION_LOOPS; loop++) {
    for (int i = 0; i < EXCAVATION_STEPS; i++) {
      moveArmSmooth(servo_angles[i][0], servo_angles[i][1], servo_angles[i][2], 20);
      
      // Check for stop command mid-loop
      if (Serial.available()) {
        String stopCheck = Serial.readStringUntil('\n');
        stopCheck.trim();
        if (stopCheck == "stop") goto stop_loop;
      }
    }
  }
  stop_loop:
  Serial.println("excavation complete.");
}

void performDump() {
  Serial.println("Performing dump action...");
  runDumpSequence();
}

void goHome() {
  Serial.println("[ARM] Returning to home");
  moveArmSmooth(90, 90, 90, 20); // Added the missing 4th argument (stepDelay)
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  pinMode(MOTOR_PIN, OUTPUT);
  
  pwm.begin();
  pwm.setPWMFreq(50);
  
  // Start at neutral positions
  updateArmPositions(90, 90, 90);
  setServoAngle(DUMP_SERVO_CH, 20);

  Serial.println("Ready. Commands: 'excavate', 'dump', 'home', 'stop'");
}

void loop() {
  if (Serial.available()) {
    // Read the full string
    String inputCmd = Serial.readStringUntil('\n');
    inputCmd.trim();          // Remove whitespace (modifies string in place)
    if (inputCmd == "IDENT?") {
      Serial.println("ID:ACT");
    }
    else if (inputCmd == "excavate") {
      performExcavate();
      Serial.println("complete");
    }
    else if (inputCmd == "home") {
      goHome();
      Serial.println("complete");
    }
    else if (inputCmd == "dump") {
      performDump();
      Serial.println("complete");
    }

  }
}