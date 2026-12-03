/*
  Mechanism ESP32: one arm servo + one dump servo.   USB serial 115200, line protocol (same style as the motor board).

    Host -> board                         Board -> host
    HELLO,1                               HELLO_ACK,1,ESP32_MECHANISM,1
    PING,seq                              PONG,seq
    ACTION,seq,ARM_DOWN|ARM_UP|DUMP       ACK,ACTION,seq   then later   DONE,seq,NAME   or   NACK,seq,CODE
    ABORT,seq                             ACK,ABORT,seq    (the running action is cancelled, servos hold position)
    (telemetry every 200 ms)              MECH,state,armDeg,dumpDeg

  Safety / design:
   * Servos are NOT attached and never move until LIMITS_CONFIRMED is true. Until then every ACTION gets NACK,seq,LIMITS_NOT_CONFIRMED.
   * Moves are slewed (SLEW_DEG_PER_S) so the arm accelerates and stops smoothly (no servo slamming).
   * The same seq is never executed twice: a repeated ACTION with the last seq just re-sends the stored result.
   * A new ACTION while one is running gets NACK,seq,BUSY.
   * Host silence for HOST_TIMEOUT_MS while busy does NOT abort a move (the move is short and bounded) but the board stays idle afterwards.

  BEFORE ENABLING: wire the servos to a separate 5-6 V supply (common ground!), measure the safe angles with the arm
  free, then set the constants below and flip LIMITS_CONFIRMED.
  Needs the ESP32Servo library (Arduino Library Manager).
*/
#include <ESP32Servo.h>

// ----------------------------- CALIBRATE THESE -----------------------------
static const int ARM_PIN  = 25;      // provisional, confirm your wiring
static const int DUMP_PIN = 26;      // provisional
static const int ARM_UP_DEG    = 20;     // arm raised (carry position)
static const int ARM_DOWN_DEG  = 110;    // arm lowered into the sand
static const int DUMP_REST_DEG = 10;     // dump servo at rest (closed)
static const int DUMP_OPEN_DEG = 95;     // dump servo open
static const int MIN_DEG = 0, MAX_DEG = 180;           // hard clamp for both servos
static const float SLEW_DEG_PER_S = 90.0f;             // arm speed
static const uint32_t DUMP_HOLD_MS = 1500;             // time the bucket stays open
static const bool LIMITS_CONFIRMED = false;            // <<< set true only after the angles above are verified
// ---------------------------------------------------------------------------

Servo arm, dump;
static const uint32_t BAUD = 115200;

enum State { IDLE, MOVING, HOLDING, RETURNING, ERRORED };
State state = IDLE;
String action = "";
long curSeq = 0, lastSeq = -1;
String lastResult = "";
float armDeg = ARM_UP_DEG, dumpDeg = DUMP_REST_DEG;
float armTarget = ARM_UP_DEG, dumpTarget = DUMP_REST_DEG;
uint32_t holdUntil = 0, lastTick = 0, lastTelem = 0;
bool attached = false;
String input = "";

static float clampDeg(float d) { return d < MIN_DEG ? MIN_DEG : (d > MAX_DEG ? MAX_DEG : d); }

void attachServos() {
  if (attached) return;
  arm.attach(ARM_PIN);
  dump.attach(DUMP_PIN);
  arm.write((int)armDeg);
  dump.write((int)dumpDeg);
  attached = true;
}

void finish(const char* result) {
  if (String(result) == "DONE") Serial.printf("DONE,%ld,%s\n", curSeq, action.c_str());
  else Serial.printf("NACK,%ld,%s\n", curSeq, result);
  lastResult = result;
  lastSeq = curSeq;
  state = IDLE;
}

bool slew(float& cur, float target, float dt) {
  float step = SLEW_DEG_PER_S * dt;
  if (fabsf(target - cur) <= step) { cur = target; return true; }
  cur += (target > cur) ? step : -step;
  return false;
}

void startAction(long seq, const String& name) {
  if (seq == lastSeq) {                                   // never replay: repeat the stored answer
    Serial.printf("ACK,ACTION,%ld\n", seq);
    if (lastResult == "DONE") Serial.printf("DONE,%ld,%s\n", seq, action.c_str());
    else Serial.printf("NACK,%ld,%s\n", seq, lastResult.c_str());
    return;
  }
  if (state == MOVING || state == HOLDING || state == RETURNING) { Serial.printf("NACK,%ld,BUSY\n", seq); return; }
  if (!LIMITS_CONFIRMED) { Serial.printf("NACK,%ld,LIMITS_NOT_CONFIRMED\n", seq); lastSeq = seq; lastResult = "LIMITS_NOT_CONFIRMED"; return; }
  if (name != "ARM_DOWN" && name != "ARM_UP" && name != "DUMP") { Serial.printf("NACK,%ld,UNKNOWN_ACTION\n", seq); return; }
  attachServos();
  curSeq = seq;
  action = name;
  Serial.printf("ACK,ACTION,%ld\n", seq);
  if (name == "ARM_DOWN") armTarget = ARM_DOWN_DEG;
  else if (name == "ARM_UP") armTarget = ARM_UP_DEG;
  else dumpTarget = DUMP_OPEN_DEG;
  state = MOVING;
}

void parseLine(String s) {
  s.trim();
  if (s == "HELLO,1") { Serial.println("HELLO_ACK,1,ESP32_MECHANISM,1"); return; }
  if (s.startsWith("PING,")) { Serial.println("PONG," + s.substring(5)); return; }
  if (s.startsWith("ABORT,")) {
    armTarget = armDeg; dumpTarget = dumpDeg;
    if (state != IDLE) { Serial.printf("ACK,ABORT,%s\n", s.substring(6).c_str()); finish("ABORTED"); }
    else Serial.printf("ACK,ABORT,%s\n", s.substring(6).c_str());
    return;
  }
  if (s.startsWith("ACTION,")) {
    int a = s.indexOf(','), b = s.indexOf(',', a + 1);
    if (b < 0) { Serial.println("ERR,ACTION_FORMAT"); return; }
    startAction(s.substring(a + 1, b).toInt(), s.substring(b + 1));
    return;
  }
  Serial.println("ERR,UNKNOWN_COMMAND");
}

void setup() {
  Serial.begin(BAUD);
  input.reserve(96);
  lastTick = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { parseLine(input); input = ""; }
    else if (c != '\r' && input.length() < 90) input += c;
    else if (input.length() >= 90) input = "";
  }
  uint32_t now = millis();
  float dt = (now - lastTick) / 1000.0f;
  lastTick = now;
  if (attached) {
    if (state == MOVING) {
      bool a = slew(armDeg, armTarget, dt), d = slew(dumpDeg, dumpTarget, dt);
      arm.write((int)clampDeg(armDeg));
      dump.write((int)clampDeg(dumpDeg));
      if (a && d) {
        if (action == "DUMP") { state = HOLDING; holdUntil = now + DUMP_HOLD_MS; }
        else finish("DONE");
      }
    } else if (state == HOLDING) {
      if (now >= holdUntil) { dumpTarget = DUMP_REST_DEG; state = RETURNING; }
    } else if (state == RETURNING) {
      bool d = slew(dumpDeg, dumpTarget, dt);
      dump.write((int)clampDeg(dumpDeg));
      if (d) finish("DONE");
    }
  }
  if (now - lastTelem >= 200) {
    lastTelem = now;
    const char* st = state == IDLE ? "IDLE" : state == MOVING ? "MOVING" : state == HOLDING ? "HOLDING" : state == RETURNING ? "RETURNING" : "ERROR";
    Serial.printf("MECH,%s,%d,%d\n", st, (int)armDeg, (int)dumpDeg);
  }
  delay(5);
}
