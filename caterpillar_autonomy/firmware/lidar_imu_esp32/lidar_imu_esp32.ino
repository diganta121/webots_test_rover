/*
  Delta2C-PRO LiDAR + BNO055 IMU  -  ESP32 sensor board (extends your Delta2C-PRO_D_V001 Stage 1 sketch)
  Board: ESP32 DevKit V1 / ESP32-WROOM
  LiDAR UART: 115200 8N1, LiDAR TX -> GPIO16 (RX2)      BNO055: I2C  SDA = GPIO21, SCL = GPIO22, address 0x28 (0x29 if ADR is high)
  USB output: 921600 baud                                Wi-Fi: TCP port 8888 (same lines as USB; commands are accepted on both)

  Arduino libraries (Library Manager): "Adafruit BNO055" and "Adafruit Unified Sensor". Preferences is part of the ESP32 core.
  NOT COMPILED OR TESTED HERE.  Build it, then run the dashboard Self-test IMU steps to verify.

  The BNO055 runs in IMUPLUS mode = gyro + accelerometer fusion with the MAGNETOMETER OFF (the rulebook forbids it).
  Yaw therefore drifts slowly; the laptop re-zeroes it every time it sees an AprilTag.
  If the BNO055 is missing or unplugged the board keeps streaming the LiDAR; CAPS says imu=0 and the laptop falls back to
  LiDAR-only. It looks for the IMU again every 5 s (hot-plug).

  LINES SENT
    STATUS,<text>   NET,...   SCAN,<id>,<speed_hz>   STAT,...                       (as in your sketch)
    P,<scan>,<angle_deg>,<dist_mm>,<quality>                                      COMPACT_POINTS=1 (default, ~21 bytes)
    P,<scan>,<angle_deg>,<dist_mm>,<quality>,<micros>                             COMPACT_POINTS=0 (your original format)
    IMU,<ts_us>,<qw>,<qx>,<qy>,<qz>,<gx>,<gy>,<gz>,<lx>,<ly>,<lz>,<ax>,<ay>,<az>,<sys>,<gyro>,<accel>,<mag>     50 Hz
          q = sensor->world quaternion, g = gyro rad/s, l = linear acceleration m/s^2 (gravity removed),
          a = acceleration including gravity m/s^2, then the four BNO055 calibration levels 0..3
    IMUSTAT,<present>,<mode>,<sys>,<gyro>,<accel>,<mag>,<saved_offsets>,<temp_C>  1 Hz
    HELLO_ACK,1,ESP32_SENSOR,1  and  CAPS,lidar=1,imu=<0|1>,imu_mode=IMUPLUS,fw=1  (answer to HELLO,1)
    ACK,<CMD>,<info>   NACK,<CMD>,<reason>   PONG,<seq>
  COMMANDS (USB or TCP, one per line)
    HELLO,1      identify (the laptop uses this to find the board; works with or without the IMU)
    PING,<seq>   -> PONG,<seq>
    IMU_CAL?     -> IMUSTAT now
    IMU_SAVE     store the current BNO055 calibration offsets in flash (restored at every boot)
    IMU_CLEAR    forget the stored offsets
    IMU_REINIT   try to (re)start the BNO055
    NET?         -> NET,STA,<ip> | NET,AP,<ip> | NET,DOWN
    WIFI,<ssid>,<password>   (USB only) store the network in flash and restart. tools/esp_wifi.py
*/
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <lwip/sockets.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

// -------------------- USER SETTINGS --------------------
static const char* WIFI_SSID = "12345678";
static const char* WIFI_PASSWORD = "12345678";
static const char* AP_SSID = "Delta2C-LiDAR";
static const char* AP_PASSWORD = "lidar1234";

static constexpr int LIDAR_RX_PIN = 16;
static constexpr int LIDAR_TX_PIN = 17;       // unused; the LiDAR is transmit-only
static constexpr uint32_t LIDAR_BAUD = 115200;
static constexpr uint32_t USB_BAUD = 921600;
static constexpr uint16_t TCP_PORT = 8888;
static constexpr size_t MAX_FRAME_SIZE = 512;
static constexpr float DISTANCE_SCALE_MM = 0.25f;
static constexpr float MAX_VALID_DISTANCE_MM = 4090.0f;

#define COMPACT_POINTS 1
static constexpr int IMU_SDA = 21, IMU_SCL = 22;
static constexpr uint8_t BNO_ADDR = 0x28;
static constexpr uint32_t IMU_PERIOD_MS = 10;      // 50 Hz
static constexpr uint32_t IMU_RETRY_MS = 5000;     // look for a missing BNO055 this often

// -------------------- UART / WIFI / IMU --------------------
HardwareSerial LidarSerial(2);
WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire);
Preferences prefs;
bool imuPresent = false;
uint32_t lastImuMs = 0, lastImuStatMs = 0, lastImuTryMs = 0;
String usbCmd = "", tcpCmd = "";

// -------------------- FRAME PARSER (unchanged from your sketch) --------------------
uint8_t frame[MAX_FRAME_SIZE];
size_t framePos = 0, expectedFrameSize = 0;
uint32_t validMeasurementFrames = 0, validSpeedFrames = 0, checksumErrors = 0, malformedFrames = 0;
uint32_t scanId = 0, lastStatsMs = 0, lastMeasurementMs = 0;
float measuredSpeedHz = 0.0f, previousStartAngle = -1.0f;
bool havePreviousStartAngle = false;

// Wi-Fi: lines are collected and sent in batches without blocking. One blocking packet per point gave ~1 kB/s and stalled the LiDAR UART.
static char tcpBuf[16384];
static size_t tcpLen = 0;
static uint32_t tcpSentMs = 0;

void flushTcp() {
  if (!tcpClient || tcpClient.fd() < 0) { tcpLen = 0; return; }
  if (!tcpLen || (tcpLen < 1400 && millis() - tcpSentMs < 30)) return;
  const int n = send(tcpClient.fd(), tcpBuf, tcpLen, MSG_DONTWAIT);
  if (n > 0) { tcpLen -= n; memmove(tcpBuf, tcpBuf + n, tcpLen); tcpSentMs = millis(); }
}

void sendLine(const char* line) {
  Serial.println(line);
  if (!tcpClient) return;
  const size_t n = strlen(line);
  if (tcpLen + n + 1 > sizeof(tcpBuf)) return;               // link too slow: drop whole lines, never half ones
  memcpy(tcpBuf + tcpLen, line, n);
  tcpLen += n;
  tcpBuf[tcpLen++] = '\n';
}

void sendStats() {
  char line[160];
  const uint32_t age = (lastMeasurementMs == 0) ? 0xFFFFFFFFUL : millis() - lastMeasurementMs;
  snprintf(line, sizeof(line), "STAT,%lu,%lu,%lu,%lu,%.2f,%lu", (unsigned long)validMeasurementFrames, (unsigned long)validSpeedFrames,
           (unsigned long)checksumErrors, (unsigned long)malformedFrames, measuredSpeedHz, (unsigned long)age);
  sendLine(line);
}

uint16_t calculateChecksum(size_t n) { uint32_t sum = 0; for (size_t i = 0; i < n; ++i) sum += frame[i]; return (uint16_t)(sum & 0xFFFF); }
bool checksumIsValid(size_t total) {
  if (total < 3) return false;
  const uint16_t rx = ((uint16_t)frame[total - 2] << 8) | frame[total - 1];
  return rx == calculateChecksum(total - 2);
}
float wrappedAngleDifference(float a, float b) { float d = b - a; while (d < 0.0f) d += 360.0f; while (d >= 360.0f) d -= 360.0f; return d; }

void processMeasurementFrame(size_t totalSize) {
  if (totalSize < 17) { ++malformedFrames; return; }
  const uint16_t dataLength = ((uint16_t)frame[6] << 8) | frame[7];
  if (dataLength != totalSize - 10 || dataLength < 10) { ++malformedFrames; return; }
  const uint16_t sampleBytes = dataLength - 7;
  if ((sampleBytes % 3) != 0) { ++malformedFrames; return; }
  const uint16_t sampleCount = sampleBytes / 3;
  if (sampleCount == 0 || (15 + sampleBytes + 2) != totalSize) { ++malformedFrames; return; }
  const float startDeg = (((uint16_t)frame[11] << 8) | frame[12]) / 100.0f;
  const float endDeg = (((uint16_t)frame[13] << 8) | frame[14]) / 100.0f;
  const float angleSpan = wrappedAngleDifference(startDeg, endDeg);
  measuredSpeedHz = frame[8] / 20.0f;
  lastMeasurementMs = millis();
  ++validMeasurementFrames;
  if ((havePreviousStartAngle && (startDeg < previousStartAngle - 180.0f)) || !havePreviousStartAngle) {
    if (havePreviousStartAngle) ++scanId;
    char scanLine[96];
    snprintf(scanLine, sizeof(scanLine), "SCAN,%lu,%.2f", (unsigned long)scanId, measuredSpeedHz);
    sendLine(scanLine);
  }
  previousStartAngle = startDeg;
  havePreviousStartAngle = true;
  size_t offset = 15;
  for (uint16_t i = 0; i < sampleCount; ++i) {
    const uint8_t quality = frame[offset];
    const uint16_t rawDistance = ((uint16_t)frame[offset + 1] << 8) | frame[offset + 2];
    offset += 3;
    if (quality == 0 || rawDistance == 0) continue;
    const float distanceMm = rawDistance * DISTANCE_SCALE_MM;
    if (distanceMm > MAX_VALID_DISTANCE_MM) continue;
    float angleDeg = startDeg + angleSpan * (((float)i + 0.5f) / (float)sampleCount);
    while (angleDeg >= 360.0f) angleDeg -= 360.0f;
    while (angleDeg < 0.0f) angleDeg += 360.0f;
    char line[112];
#if COMPACT_POINTS
    snprintf(line, sizeof(line), "P,%lu,%.1f,%d,%u", (unsigned long)scanId, angleDeg, (int)(distanceMm + 0.5f), quality);
#else
    snprintf(line, sizeof(line), "P,%lu,%.2f,%.1f,%u,%lu", (unsigned long)scanId, angleDeg, distanceMm, quality, (unsigned long)micros());
#endif
    sendLine(line);
  }
}

void processSpeedFrame(size_t totalSize) {
  if (totalSize != 11 || frame[6] != 0 || frame[7] != 1) { ++malformedFrames; return; }
  measuredSpeedHz = frame[8] / 20.0f;
  ++validSpeedFrames;
}

void processCompleteFrame(size_t totalSize) {
  if (frame[0] != 0xAA || frame[4] != 0x61) { ++malformedFrames; return; }
  if (frame[3] != 0x13 && frame[3] != 0x11) { ++malformedFrames; return; }
  if (!checksumIsValid(totalSize)) { ++checksumErrors; return; }
  if (frame[5] == 0xAD) processMeasurementFrame(totalSize);
  else if (frame[5] == 0xAE) processSpeedFrame(totalSize);
  else ++malformedFrames;
}

void resetParser() { framePos = 0; expectedFrameSize = 0; }
void feedLidarByte(uint8_t value) {
  if (framePos == 0) { if (value != 0xAA) return; frame[framePos++] = value; return; }
  if (framePos >= MAX_FRAME_SIZE) { ++malformedFrames; resetParser(); return; }
  frame[framePos++] = value;
  if (framePos == 3) {
    const uint16_t lengthField = ((uint16_t)frame[1] << 8) | frame[2];
    expectedFrameSize = (size_t)lengthField + 2;
    if (expectedFrameSize < 11 || expectedFrameSize > MAX_FRAME_SIZE) { ++malformedFrames; resetParser(); return; }
  }
  if (expectedFrameSize > 0 && framePos == expectedFrameSize) { processCompleteFrame(framePos); resetParser(); }
}

// -------------------- BNO055 --------------------
static const uint8_t OFFSET_REG = 0x55;       // 22 bytes of sensor offsets + radii
bool readOffsets(uint8_t* buf) {
  bno.setMode(OPERATION_MODE_CONFIG); delay(25);
  Wire.beginTransmission(BNO_ADDR); Wire.write(OFFSET_REG);
  if (Wire.endTransmission() != 0) { bno.setMode(OPERATION_MODE_IMUPLUS); return false; }
  Wire.requestFrom((int)BNO_ADDR, 22);
  for (int i = 0; i < 22 && Wire.available(); ++i) buf[i] = Wire.read();
  bno.setMode(OPERATION_MODE_IMUPLUS); delay(20);
  return true;
}
void writeOffsets(const uint8_t* buf) {
  bno.setMode(OPERATION_MODE_CONFIG); delay(25);
  Wire.beginTransmission(BNO_ADDR); Wire.write(OFFSET_REG);
  for (int i = 0; i < 22; ++i) Wire.write(buf[i]);
  Wire.endTransmission();
  delay(10);
}

bool startImu() {
  if (!bno.begin(OPERATION_MODE_CONFIG)) { imuPresent = false; return false; }
  // no setExtCrystalUse(true): on a board without the 32 kHz crystal the chip then outputs only zeros
  prefs.begin("bno", true);
  uint8_t buf[22];
  if (prefs.getBytes("off", buf, 22) == 22) writeOffsets(buf);       // restore the saved calibration
  prefs.end();
  bno.setMode(OPERATION_MODE_IMUPLUS);                                // gyro + accel only: NO magnetometer
  delay(30);
  imuPresent = true;
  sendLine("STATUS,BNO055_OK_IMUPLUS");
  return true;
}

bool haveSavedOffsets() { prefs.begin("bno", true); bool r = prefs.getBytesLength("off") == 22; prefs.end(); return r; }

void sendImuStat() {
  char line[120];
  uint8_t s = 0, g = 0, a = 0, m = 0;
  float temp = 0;
  if (imuPresent) { bno.getCalibration(&s, &g, &a, &m); temp = bno.getTemp(); }
  snprintf(line, sizeof(line), "IMUSTAT,%d,IMUPLUS,%u,%u,%u,%u,%d,%.1f", imuPresent ? 1 : 0, s, g, a, m, haveSavedOffsets() ? 1 : 0, temp);
  sendLine(line);
}

void sendImu() {
  imu::Quaternion q = bno.getQuat();
  imu::Vector<3> gy = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);        // rad/s with recent Adafruit library versions
  imu::Vector<3> li = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);      //   (the self-test checks the scale: imu.gyro_scale)
  imu::Vector<3> ac = bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  uint8_t s = 0, g = 0, a = 0, m = 0;
  bno.getCalibration(&s, &g, &a, &m);
  // a reading of all zeros means the sensor dropped off the bus
  // ... but the first fusion samples after a start are zero too: only 0.5 s of nothing but zeros counts as lost. Zeros are never sent.
  static uint8_t zeros = 0;
  if (q.w() == 0 && q.x() == 0 && q.y() == 0 && q.z() == 0) {
    if (++zeros >= 50) { zeros = 0; imuPresent = false; sendLine("STATUS,BNO055_LOST"); }
    return;
  }
  zeros = 0;
  char line[260];
  snprintf(line, sizeof(line), "IMU,%lu,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%u",
           (unsigned long)micros(), q.w(), q.x(), q.y(), q.z(), gy.x(), gy.y(), gy.z(), li.x(), li.y(), li.z(), ac.x(), ac.y(), ac.z(), s, g, a, m);
  sendLine(line);
}

// -------------------- COMMANDS --------------------
void printNet() {
  if (WiFi.status() == WL_CONNECTED) sendLine((String("NET,STA,") + WiFi.localIP().toString()).c_str());
  else if (WiFi.getMode() == WIFI_AP) sendLine((String("NET,AP,") + WiFi.softAPIP().toString()).c_str());
  else sendLine("NET,DOWN");
}

void saveWifi(const String& c) {
  const int k = c.indexOf(',', 5);
  if (k < 0) { sendLine("NACK,WIFI,FORMAT"); return; }
  prefs.begin("net", false); prefs.putString("ssid", c.substring(5, k)); prefs.putString("pass", c.substring(k + 1)); prefs.end();
  sendLine("ACK,WIFI,restarting");
  delay(200);
  ESP.restart();
}

void handleCommand(String c, bool fromUsb) {
  c.trim();
  if (c == "NET?") { printNet(); return; }
  if (fromUsb && c.startsWith("WIFI,")) { saveWifi(c); return; }
  if (c == "HELLO,1") {
    sendLine("HELLO_ACK,1,ESP32_SENSOR,1");
    char l[100]; snprintf(l, sizeof(l), "CAPS,lidar=1,imu=%d,imu_mode=IMUPLUS,fw=1", imuPresent ? 1 : 0); sendLine(l);
  } else if (c.startsWith("PING,")) {
    sendLine((String("PONG,") + c.substring(5)).c_str());
  } else if (c == "IMU_CAL?") {
    sendImuStat();
  } else if (c == "IMU_SAVE") {
    if (!imuPresent) { sendLine("NACK,IMU_SAVE,NOT_PRESENT"); return; }
    uint8_t buf[22];
    if (readOffsets(buf)) { prefs.begin("bno", false); prefs.putBytes("off", buf, 22); prefs.end(); sendLine("ACK,IMU_SAVE,ok"); }
    else sendLine("NACK,IMU_SAVE,I2C_ERROR");
  } else if (c == "IMU_CLEAR") {
    prefs.begin("bno", false); prefs.remove("off"); prefs.end(); sendLine("ACK,IMU_CLEAR,ok");
  } else if (c == "IMU_REINIT") {
    if (startImu()) sendLine("ACK,IMU_REINIT,ok"); else sendLine("NACK,IMU_REINIT,NOT_FOUND");
  } else if (c.length()) {
    sendLine("NACK,UNKNOWN,command");
  }
}

void readCommands() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { handleCommand(usbCmd, true); usbCmd = ""; } else if (ch != '\r' && usbCmd.length() < 120) usbCmd += ch;
  }
  if (tcpClient && tcpClient.connected()) {
    while (tcpClient.available()) {
      char ch = tcpClient.read();
      if (ch == '\n') { handleCommand(tcpCmd, false); tcpCmd = ""; } else if (ch != '\r' && tcpCmd.length() < 60) tcpCmd += ch;
    }
  }
}

// -------------------- WIFI (as in your sketch) --------------------
void startNetwork() {
  prefs.begin("net", false);                                    // stored by the WIFI command, else the defaults above
  const String ssid = prefs.getString("ssid", WIFI_SSID), pass = prefs.getString("pass", WIFI_PASSWORD);
  prefs.end();
  const bool credentialsConfigured = ssid != "YOUR_WIFI_NAME" && ssid.length() > 0;
  if (credentialsConfigured) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);                                      // modem sleep stalls the stream for seconds
    WiFi.begin(ssid.c_str(), pass.c_str());
    Serial.print("STATUS,WIFI_CONNECTING");
    const uint32_t started = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - started < 12000) { delay(250); Serial.print("."); }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      tcpServer.begin(); tcpServer.setNoDelay(true);
      Serial.print("NET,STA,"); Serial.println(WiFi.localIP());
      Serial.printf("NET,TCP_PORT,%u\n", TCP_PORT);
      return;
    }
  }
  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(AP_SSID, AP_PASSWORD)) {
    tcpServer.begin(); tcpServer.setNoDelay(true);
    Serial.print("NET,AP,"); Serial.println(WiFi.softAPIP());
    Serial.printf("NET,TCP_PORT,%u\n", TCP_PORT);
  } else {
    Serial.println("STATUS,WIFI_START_FAILED");
  }
}

void serviceTcpClient() {
  WiFiClient incoming = tcpServer.available();
  if (incoming) {
    if (tcpClient && tcpClient.connected()) tcpClient.stop();
    tcpClient = incoming;
    tcpClient.setNoDelay(true);
    tcpLen = 0;
    sendLine("STATUS,CONNECTED_SENSOR_BOARD");
  }
  if (tcpClient && !tcpClient.connected()) tcpClient.stop();
}

// -------------------- SETUP / LOOP --------------------
void setup() {
  Serial.begin(USB_BAUD);
  delay(300);
  LidarSerial.setRxBufferSize(4096);                 // I2C reads and Wi-Fi never cost LiDAR bytes
  LidarSerial.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(100000);       // BNO055 stretches the clock: at 400 kHz the ESP32 reads zeros (as in the -nowifi sketch)
  Wire.setTimeOut(50);
  Serial.println();
  Serial.println("STATUS,SENSOR_BOARD_BOOT");
  Serial.println("STATUS,LIDAR_UART2_115200");
  startNetwork();
  delay(700);                                        // BNO055 needs ~650 ms after power-up before it answers
  if (!startImu()) Serial.println("STATUS,BNO055_ABSENT_LIDAR_ONLY");
  lastImuTryMs = millis();
}

void loop() {
  while (LidarSerial.available() > 0) feedLidarByte((uint8_t)LidarSerial.read());     // keep the LiDAR UART drained first
  serviceTcpClient();
  flushTcp();
  readCommands();
  const uint32_t now = millis();
  if (imuPresent) {
    if (now - lastImuMs >= IMU_PERIOD_MS) { lastImuMs = now; sendImu(); }
    if (now - lastImuStatMs >= 1000) { lastImuStatMs = now; sendImuStat(); }
  } else {
    if (now - lastImuTryMs >= IMU_RETRY_MS) { lastImuTryMs = now; if (startImu()) sendLine("STATUS,BNO055_FOUND"); }
    if (now - lastImuStatMs >= 1000) { lastImuStatMs = now; sendImuStat(); }
  }
  if (now - lastStatsMs >= 2000) { lastStatsMs = now; sendStats(); }
}
