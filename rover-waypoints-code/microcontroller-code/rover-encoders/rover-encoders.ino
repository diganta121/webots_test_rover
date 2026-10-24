#include <Arduino.h>

/*************************************************************
 * ESP32 4-Wheel Rover Encoder Distance Measurement
 * Motors: PGM45775-19.2K (Quadrature Encoders)
 * Driver: MDD10A Rev2
 * Wheel Radius: 7.5 cm (0.075m)
 *************************************************************/

// ---------------- ENCODER PINS ----------------
#define M1_ENC_A 32 // Front Left
#define M1_ENC_B 33
#define M2_ENC_A 25 // Front Right
#define M2_ENC_B 26
#define M3_ENC_A 27 // Rear Left
#define M3_ENC_B 14
#define M4_ENC_A 12 // Rear Right
#define M4_ENC_B 13
 
// ---------------- ROBOT CONSTANTS ----------------
#define WHEEL_RADIUS 0.075 // meters
#define MOTOR_PPR 775.0    
#define GEAR_RATIO 19.2
#define QUAD_FACTOR 4.0

#define PPR (MOTOR_PPR * GEAR_RATIO * QUAD_FACTOR)
#define DIST_PER_COUNT ((2.0 * PI * WHEEL_RADIUS) / PPR)

// ---------------- ENCODER COUNTS ----------------
volatile long m1_count = 0;
volatile long m2_count = 0;
volatile long m3_count = 0;
volatile long m4_count = 0;

volatile uint8_t m1_last, m2_last, m3_last, m4_last;

bool identified = false;

// ---------------- FUNCTION PROTOTYPES (Fixes Scope Errors) ----------------
void IRAM_ATTR m1_isr();
void IRAM_ATTR m2_isr();
void IRAM_ATTR m3_isr();
void IRAM_ATTR m4_isr();
void updateEncoder(volatile long &count, volatile uint8_t &last, uint8_t A, uint8_t B);

void setup() {
  Serial.begin(115200);

  pinMode(M1_ENC_A, INPUT_PULLUP);
  pinMode(M1_ENC_B, INPUT_PULLUP);
  pinMode(M2_ENC_A, INPUT_PULLUP);
  pinMode(M2_ENC_B, INPUT_PULLUP);
  pinMode(M3_ENC_A, INPUT_PULLUP);
  pinMode(M3_ENC_B, INPUT_PULLUP);
  pinMode(M4_ENC_A, INPUT_PULLUP);
  pinMode(M4_ENC_B, INPUT_PULLUP);

  m1_last = (digitalRead(M1_ENC_A) << 1) | digitalRead(M1_ENC_B);
  m2_last = (digitalRead(M2_ENC_A) << 1) | digitalRead(M2_ENC_B);
  m3_last = (digitalRead(M3_ENC_A) << 1) | digitalRead(M3_ENC_B);
  m4_last = (digitalRead(M4_ENC_A) << 1) | digitalRead(M4_ENC_B);

  attachInterrupt(digitalPinToInterrupt(M1_ENC_A), m1_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M1_ENC_B), m1_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_ENC_A), m2_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_ENC_B), m2_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M3_ENC_A), m3_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M3_ENC_B), m3_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M4_ENC_A), m4_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M4_ENC_B), m4_isr, CHANGE);

  Serial.println("ESP32 Rover Encoder System Ready");
}

void loop() {
  // Identity Check
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "IDENT?") {
      Serial.println("ID:ENC");
      identified = true;
    }
  }

  static unsigned long lastSend = 0;
  if ((millis() - lastSend > 100) && identified) {
    long c1, c2, c3, c4;

    // Atomic read of counts
    noInterrupts();
    c1 = m1_count; c2 = m2_count; c3 = m3_count; c4 = m4_count;
    interrupts();

    // Calculate individual wheel distances in meters
    double d1 = c1 * DIST_PER_COUNT; // Front Left
    double d2 = c2 * DIST_PER_COUNT; // Front Right
    double d3 = c3 * DIST_PER_COUNT; // Rear Left
    double d4 = c4 * DIST_PER_COUNT; // Rear Right

    // Average distances for each side (in Meters)
    double leftDistM = (d1 + d3) / 2.0;
    double rightDistM = (d2 + d4) / 2.0;

    // Convert to CM for the required "D:LeftCM,RightCM" format
    double distLCM = leftDistM * 100.0;
    double distRCM = rightDistM * 100.0;

    // --- OUTPUT IN CORRECT FORMAT ---
    Serial.print("D:");
    Serial.print(distLCM, 2);
    Serial.print(",");
    Serial.println(distRCM, 2);

    lastSend = millis();
  }
}

// ---------------- QUADRATURE DECODER LOGIC ----------------
void updateEncoder(volatile long &count, volatile uint8_t &last, uint8_t A, uint8_t B) {
  uint8_t current = (A << 1) | B;
  if (last == current) return;

  if ((last == 0b00 && current == 0b01) || (last == 0b01 && current == 0b11) ||
      (last == 0b11 && current == 0b10) || (last == 0b10 && current == 0b00)) {
    count++;
  } else {
    count--;
  }
  last = current;
}

// ---------------- ISRs ----------------
void IRAM_ATTR m1_isr() { updateEncoder(m1_count, m1_last, digitalRead(M1_ENC_A), digitalRead(M1_ENC_B)); }
void IRAM_ATTR m2_isr() { updateEncoder(m2_count, m2_last, digitalRead(M2_ENC_A), digitalRead(M2_ENC_B)); }
void IRAM_ATTR m3_isr() { updateEncoder(m3_count, m3_last, digitalRead(M3_ENC_A), digitalRead(M3_ENC_B)); }
void IRAM_ATTR m4_isr() { updateEncoder(m4_count, m4_last, digitalRead(M4_ENC_A), digitalRead(M4_ENC_B)); }