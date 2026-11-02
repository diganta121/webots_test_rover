/*
  ESP32 #2: 1-DOF bulldozer arm servo + dump servo.
  Laptop owns mission sequencing. Motor ESP32 owns chassis drive.
  Commands: HELLO,1 / ACTION,seq,ARM_DOWN / ARM_UP / DUMP / CANCEL,seq
  Replies: HELLO_ACK,1,ESP32_MECHANISM,1 / ACK / DONE / NACK

  IMPORTANT: GPIO 25/26 and the angles below are provisional. Confirm your
  actual board pinout, servo supply, mechanical endpoints and safe angles
  before enabling servo power. Use a separate suitable 5-6 V servo supply
  with common ground; do not power high-torque servos from the ESP32 5 V pin.
*/
#include <Arduino.h>
#include <ESP32Servo.h>

static const bool MECHANISM_ENABLED = false;  // Set true only after pin/angle calibration.
static const uint8_t ARM_SERVO_PIN = 25;   // CONFIRM before wiring
static const uint8_t DUMP_SERVO_PIN = 26;  // CONFIRM before wiring
static const int ARM_UP_DEG = 35;          // CALIBRATE
static const int ARM_DOWN_DEG = 115;       // CALIBRATE
static const int DUMP_STOW_DEG = 20;       // CALIBRATE
static const int DUMP_OPEN_DEG = 120;      // CALIBRATE
static const uint32_t SERVO_SETTLE_MS = 1200;
static const uint32_t ACTION_TIMEOUT_MS = 15000;

Servo armServo, dumpServo;
bool servosAttached = false;
bool busy = false;
uint32_t activeSeq = 0, started = 0;
String activeAction, input;
int phase = 0;

void attachServos() {
  if (servosAttached) return;
  armServo.setPeriodHertz(50);
  dumpServo.setPeriodHertz(50);
  armServo.attach(ARM_SERVO_PIN, 500, 2500);
  dumpServo.attach(DUMP_SERVO_PIN, 500, 2500);
  armServo.write(ARM_UP_DEG);
  dumpServo.write(DUMP_STOW_DEG);
  servosAttached = true;
}

void finishAction() {
  Serial.printf("DONE,%lu,%s\n", (unsigned long)activeSeq, activeAction.c_str());
  busy = false;
  activeAction = "";
  phase = 0;
}

void stopAction() {
  // Servos hold their current commanded positions; do not detach under load.
  busy = false;
  activeAction = "";
  phase = 0;
}

bool startAction(const String &action) {
  if (!MECHANISM_ENABLED) return false;
  attachServos();
  if (action == "ARM_DOWN") {
    armServo.write(ARM_DOWN_DEG);
    phase = 0;
  } else if (action == "ARM_UP") {
    armServo.write(ARM_UP_DEG);
    phase = 0;
  } else if (action == "DUMP") {
    dumpServo.write(DUMP_OPEN_DEG);
    phase = 1;  // Open, then return to stow after settle time.
  } else {
    return false;
  }
  return true;
}

void handleLine(String s) {
  s.trim();
  if (s == "HELLO,1") {
    Serial.println("HELLO_ACK,1,ESP32_MECHANISM,1");
    return;
  }
  if (s.startsWith("CANCEL,")) {
    if (busy) {
      uint32_t seq = (uint32_t)s.substring(7).toInt();
      if (seq == activeSeq) {
        stopAction();
        Serial.printf("NACK,%lu,CANCELLED\n", (unsigned long)seq);
      }
    }
    return;
  }
  if (!s.startsWith("ACTION,")) return;
  int a=s.indexOf(','), b=s.indexOf(',',a+1);
  if (a<0 || b<0) return;
  uint32_t seq=(uint32_t)s.substring(a+1,b).toInt();
  String action=s.substring(b+1);
  if (busy) {
    Serial.printf("NACK,%lu,BUSY\n",(unsigned long)seq);
    return;
  }
  if (!startAction(action)) {
    Serial.printf("NACK,%lu,UNKNOWN_OR_DISABLED_ACTION\n",(unsigned long)seq);
    return;
  }
  activeSeq=seq;
  activeAction=action;
  started=millis();
  busy=true;
  Serial.printf("ACK,%lu,%s\n",(unsigned long)seq,action.c_str());
}

void setup() {
  Serial.begin(115200);
  input.reserve(120);
  // Attach only when first action arrives. No motion is initiated at boot.
}

void loop() {
  while (Serial.available()) {
    char c=(char)Serial.read();
    if (c=='\n') { handleLine(input); input=""; }
    else if (c!='\r' && input.length()<120) input+=c;
    else if (input.length()>=120) input="";
  }
  if (!busy) return;
  uint32_t elapsed=millis()-started;
  if (elapsed>ACTION_TIMEOUT_MS) {
    stopAction();
    Serial.printf("NACK,%lu,ACTION_TIMEOUT\n",(unsigned long)activeSeq);
    return;
  }
  if (elapsed>=SERVO_SETTLE_MS) {
    if (activeAction=="DUMP" && phase==1) {
      dumpServo.write(DUMP_STOW_DEG);
      phase=2;
      started=millis();
    } else {
      finishAction();
    }
  }
}
