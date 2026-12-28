/*
  ESP32-WROOM-32 motor controller for Caterpillar autonomy.
  DRV8871 inputs: M1 (left) IN1=TX2/GPIO17, IN2=D5/GPIO5;
    M2 (right) IN1=D4/GPIO4, IN2=RX2/GPIO16.
  iBUS RX GPIO13, CH1 steering, CH2 throttle, CH5 manual override.
  Protocol: HELLO,1 / DRIVE,seq,left,right / STOP,seq / PING,seq
  Telemetry: HELLO_ACK,1,ESP32_ROVER,1 / RC,ch5,left,right

  Wi-Fi (2026-12-28): the same lines on TCP port 8888, telemetry at 10 Hz there. USB keeps working.
  Network: "WIFI,ssid,password" (USB only, stored on the board). "NET?" prints the address.

  Safety policy: valid CH5 > 1500 = manual; valid receiver at/below threshold = host autonomy;
  no valid receiver = host autonomy (not a receiver failsafe stop). Host command timeout always stops.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <lwip/sockets.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
static const int RX_IBUS = 13;
static const int IN1_PIN[2] = { 17, 4 };    // [0] = M1/left, [1] = M2/right
static const int IN2_PIN[2] = { 5, 16 };
// Encoder hardware is not installed yet. Keep false until encoder wiring/CPR are defined.
static const bool USE_ENCODERS = false;
// Physical drive geometry is also mirrored in config/robot.yaml.
static const float WHEEL_DIAMETER_M = 0.160f;
static const float MAX_WHEEL_RPM = 50.0f;
static const bool INV[2] = { false, false };   // flip a side that spins the wrong way
static const int CH_STEER = 0, CH_THROTTLE = 1, CH5 = 4, OVERRIDE = 1500;
static const uint32_t BAUD = 115200, IBUS_TIMEOUT = 300, HOST_TIMEOUT = 300;
static const int PWM_MAX = 255;
static const uint32_t PWM_HZ = 20000;
static const uint8_t PWM_BITS = 8;
uint8_t frame[32];
int fi = 0;
uint16_t ch[14] = { 0 };
bool rcValid = false;
uint32_t lastRC = 0, lastHost = 0, lastTelem = 0;
int hostL = 0, hostR = 0, rcL = 0, rcR = 0, rc5 = 0;
bool hostSeen = false;
String input, tcpInput;
static const uint16_t TCP_PORT = 8888;
static const uint32_t TCP_TELEM_MS = 100;
WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;
Preferences prefs;
bool netUp = false;
uint32_t lastTcpTelem = 0;

// Never blocks: a line that does not fit in the socket buffer is dropped. A blocking write to a lost peer would stall loop() and the timeout below.
void tcpLine(const String &line) {
  if (!tcpClient || tcpClient.fd() < 0) return;
  String out = line + "\n";
  send(tcpClient.fd(), out.c_str(), out.length(), MSG_DONTWAIT);
}
void reply(const String &line) {
  Serial.println(line);
  tcpLine(line);
}
void hostStop() {
  hostL = 0;
  hostR = 0;
}
static const bool BRAKE_ON_ZERO = false;   // true = brake when command is 0, false = coast
static const bool SLOW_DECAY = false;      // true = slow-decay PWM (try if low PWM won't move it)

// pwm index: side*2 = IN1, side*2+1 = IN2   (side 0 = left, 1 = right)
static inline int pwmPin(int idx) { return (idx & 1) ? IN2_PIN[idx >> 1] : IN1_PIN[idx >> 1]; }

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmBegin() {
  for (int i = 0; i < 4; i++) {
    ledcAttach(pwmPin(i), PWM_HZ, PWM_BITS);
    ledcWrite(pwmPin(i), 0);
  }
}
void pwmWriteIdx(int idx, int v) { ledcWrite(pwmPin(idx), v); }
#else
void pwmBegin() {
  for (int i = 0; i < 4; i++) {
    ledcSetup(i, PWM_HZ, PWM_BITS);
    ledcAttachPin(pwmPin(i), i);
    ledcWrite(i, 0);
  }
}
void pwmWriteIdx(int idx, int v) { ledcWrite(idx, v); }
#endif

void setSide(int side, int v) {
  v = constrain(v, -255, 255);
  if (INV[side]) v = -v;
  int a, b;
  if (v == 0) {
    a = b = BRAKE_ON_ZERO ? 255 : 0;
  } else {
    int d = abs(v);
    if (v > 0) {                       // forward: PWM on IN1
      a = SLOW_DECAY ? 255 : d;
      b = SLOW_DECAY ? 255 - d : 0;
    } else {                           // reverse: PWM on IN2
      a = SLOW_DECAY ? 255 - d : 0;
      b = SLOW_DECAY ? 255 : d;
    }
  }
  pwmWriteIdx(side * 2, a);
  pwmWriteIdx(side * 2 + 1, b);
}

void stopAll() {
  const int duty = BRAKE_ON_ZERO ? 255 : 0;
  for (int i = 0; i < 4; i++) pwmWriteIdx(i, duty);
}

void drive(int l, int r) {
  setSide(0, constrain(l, -255, 255));   // left  (FL + RL)
  setSide(1, constrain(r, -255, 255));   // right (FR + RR)
}

int channelCmd(uint16_t v) {
  int x = constrain((int)v, 1000, 2000) - 1500;
  if (abs(x) <= 25) return 0;
  x += x > 0 ? -25 : 25;
  return constrain(map(x, -475, 475, -255, 255), -255, 255);
}
bool validFrame() {
  if (frame[0] != 0x20 || frame[1] != 0x40) return false;
  uint16_t sum = 0xFFFF;
  for (int i = 0; i < 30; i++) sum -= frame[i];
  return sum == ((uint16_t)frame[30] | ((uint16_t)frame[31] << 8));
}
void acceptFrame() {
  for (int i = 0; i < 14; i++) ch[i] = (uint16_t)frame[2 + 2 * i] | ((uint16_t)frame[3 + 2 * i] << 8);
  for (int i = 0; i < 5; i++)
    if (ch[i] < 750 || ch[i] > 2250) return;
  rcValid = true;
  lastRC = millis();
  rc5 = ch[CH5];
  int s = channelCmd(ch[CH_STEER]), t = channelCmd(ch[CH_THROTTLE]);
  rcL = constrain(t + s, -255, 255);
  rcR = constrain(t - s, -255, 255);
  int mx = max(abs(rcL), abs(rcR));
  if (mx > 255) {
    rcL = rcL * 255 / mx;
    rcR = rcR * 255 / mx;
  }
}
void readIBUS() {
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (fi == 0) {
      if (b == 0x20) frame[fi++] = b;
      continue;
    }
    if (fi == 1) {
      if (b == 0x40) frame[fi++] = b;
      else fi = (b == 0x20) ? 1 : 0;
      continue;
    }
    frame[fi++] = b;
    if (fi == 32) {
      if (validFrame()) acceptFrame();
      fi = 0;
    }
  }
  if (rcValid && millis() - lastRC > IBUS_TIMEOUT) {
    rcValid = false;
    rc5 = 0;
    rcL = rcR = 0;
  }
}
void printNet() {
  if (WiFi.status() == WL_CONNECTED) reply("NET,STA," + WiFi.localIP().toString());
  else reply("NET,DOWN");
}
void parseLine(String s, bool fromUsb) {
  s.trim();

  if (s == "NET?") {
    printNet();
    return;
  }

  if (fromUsb && s.startsWith("WIFI,")) {
    int k = s.indexOf(',', 5);
    if (k < 0) {
      reply("ERR,WIFI_FORMAT");
      return;
    }
    prefs.putString("ssid", s.substring(5, k));
    prefs.putString("pass", s.substring(k + 1));
    WiFi.disconnect();
    WiFi.begin(s.substring(5, k).c_str(), s.substring(k + 1).c_str());
    netUp = false;
    reply("ACK,WIFI");
    return;
  }

  if (s == "HELLO,1") {
    reply("HELLO_ACK,1,ESP32_ROVER,1");
    return;
  }

  if (s.startsWith("PING,")) {
    reply("PONG," + s.substring(5));
    return;
  }

  if (s.startsWith("DRIVE,")) {
    long q, l, r;

    int a = s.indexOf(',');
    int b = s.indexOf(',', a + 1);
    int c = s.indexOf(',', b + 1);

    if (a < 0 || b < 0 || c < 0) {
      reply("ERR,DRIVE_FORMAT");
      return;
    }

    if (sscanf(s.c_str() + a + 1, "%ld,%ld,%ld",
               &q, &l, &r) == 3) {

      if (l < -255 || l > 255 || r < -255 || r > 255) {
        reply("ERR,DRIVE_RANGE");
        return;
      }

      hostL = l;
      hostR = r;
      hostSeen = true;
      lastHost = millis();

      reply("ACK,DRIVE," + String(q) + "," + String(l) + "," + String(r));
    } else {
      reply("ERR,DRIVE_PARSE");
    }

    return;
  }

  if (s.startsWith("STOP,")) {
    String seq = s.substring(5);

    hostL = 0;
    hostR = 0;
    hostSeen = true;
    lastHost = millis();

    stopAll();

    reply("ACK,STOP," + seq);
    return;
  }

  reply("ERR,UNKNOWN_COMMAND");
}
void readUSB() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      parseLine(input, true);
      input = "";
    } else if (c != '\r' && input.length() < 120) input += c;
    else if (input.length() >= 120) input = "";
  }
}
void readNet() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != netUp) {
    netUp = up;
    if (up) {
      tcpServer.begin();
      tcpServer.setNoDelay(true);
    } else {
      tcpClient.stop();
      hostStop();
    }
    printNet();
  }
  if (!up) return;
  WiFiClient incoming = tcpServer.available();
  if (incoming) {                      // the newest client wins (a dead old one must not lock the board)
    tcpClient.stop();
    hostStop();
    tcpClient = incoming;
    tcpClient.setNoDelay(true);
    tcpInput = "";
  }
  for (int n = 0; n < 256 && tcpClient.available(); n++) {
    char c = tcpClient.read();
    if (c == '\n') {
      parseLine(tcpInput, false);
      tcpInput = "";
    } else if (c != '\r' && tcpInput.length() < 120) tcpInput += c;
    else if (tcpInput.length() >= 120) tcpInput = "";
  }
}
void setup() {
  (void)USE_ENCODERS;
  (void)WHEEL_DIAMETER_M;
  (void)MAX_WHEEL_RPM;
    for (int i = 0; i < 2; i++) {
    pinMode(IN1_PIN[i], OUTPUT);
    pinMode(IN2_PIN[i], OUTPUT);
    digitalWrite(IN1_PIN[i], LOW);
    digitalWrite(IN2_PIN[i], LOW);
  }
  pwmBegin();
  stopAll();
  Serial.begin(BAUD);
  Serial2.begin(BAUD, SERIAL_8N1, RX_IBUS, -1);
  input.reserve(128);
  tcpInput.reserve(128);
  prefs.begin("net", false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(prefs.getString("ssid", "12345678").c_str(), prefs.getString("pass", "12345678").c_str());
}
void loop() {
  readIBUS();
  readUSB();
  readNet();
  if (millis() - lastHost > HOST_TIMEOUT) hostStop();
  bool manual = rcValid && rc5 > OVERRIDE;
  if (manual) drive(rcL, rcR);
  else drive(hostL, hostR);
  if (millis() - lastTelem >= 50) {
    lastTelem = millis();
    Serial.printf("RC,%d,%d,%d\n", rcValid ? rc5 : 0, rcValid ? rcL : 0, rcValid ? rcR : 0);
  }
  if (millis() - lastTcpTelem >= TCP_TELEM_MS) {
    lastTcpTelem = millis();
    tcpLine("RC," + String(rcValid ? rc5 : 0) + "," + String(rcValid ? rcL : 0) + "," + String(rcValid ? rcR : 0));
  }
}
