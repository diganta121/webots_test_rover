
/*
   ============================================================
   ESP32 ROVER MOTOR CONTROLLER
   Board: ESP32 DevKit V1, ESP32-WROOM-32
   IMU_TYPE: 0 (No IMU)

   Receiver: FlySky FS-iA10B, iBUS
   Motor drivers: Cytron MDD10A (PWM + DIR)

   CONTROL PRIORITY:
     CH5 > 1500  -> FlySky manual override
     CH5 <= 1500 -> Laptop autonomous control

   SERIAL PROTOCOL:
     HELLO,1
     PING,n
     DRIVE,n,left,right
     STOP,n
     ACTION,n,EXCAVATE
     ACTION,n,DUMP

   Responses:
     HELLO_ACK,1,ESP32_ROVER,1
     PONG,n
     RC,ch5,left,right
     ACK,n,ACTION
     DONE,n,ACTION
     NACK,n,reason

   Serial: USB Serial, 115200 baud
   iBUS:   Serial2 RX GPIO13, 115200 baud

   No IMU or I2C initialization.
   ============================================================
*/

#include <Arduino.h>

#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif

// ============================================================
// CONFIGURATION
// ============================================================

#define IMU_TYPE 0

static const uint32_t USB_BAUD = 115200;
static const uint32_t IBUS_BAUD = 115200;

// Receiver
static const int IBUS_RX_PIN = 13;
static const uint8_t IBUS_CHANNEL_COUNT = 14;

static const uint8_t CH_STEERING = 0;  // CH1
static const uint8_t CH_THROTTLE = 1;  // CH2
static const uint8_t CH_OVERRIDE = 4;  // CH5

static const int MANUAL_OVERRIDE_THRESHOLD = 1500;

// Motor PWM
static const uint32_t PWM_FREQUENCY = 20000;
static const uint8_t PWM_RESOLUTION = 8;
static const int PWM_MAX = 255;

// Your exact pin mapping:
//                 FL  FR  RL  RR
static const uint8_t MOTOR_PWM_PINS[4] = {
  5, 4, 18, 21
};

static const uint8_t MOTOR_DIR_PINS[4] = {
  17, 16, 12, 22
};

// Change an individual value to true if that motor
// physically rotates in the opposite direction.
static const bool MOTOR_INVERT[4] = {
  false, false, false, false
};

// Motor indices
static const uint8_t MOTOR_FL = 0;
static const uint8_t MOTOR_FR = 1;
static const uint8_t MOTOR_RL = 2;
static const uint8_t MOTOR_RR = 3;

// iBUS safety
static const uint32_t IBUS_TIMEOUT_MS = 300;

// Laptop safety
static const uint32_t HOST_DRIVE_TIMEOUT_MS = 300;

// Serial telemetry
static const uint32_t RC_TELEMETRY_INTERVAL_MS = 50;

// Mechanism safety timeout
static const uint32_t MECHANISM_TIMEOUT_MS = 120000;

// Set true only after implementing the three mechanism hooks.
static const bool MECHANISM_ACTIONS_ENABLED = false;


// ============================================================
// GLOBAL STATE
// ============================================================

// iBUS
uint16_t ibusChannels[IBUS_CHANNEL_COUNT] = {0};

uint8_t ibusFrame[32];
uint8_t ibusFrameIndex = 0;

bool receiverValid = false;
uint32_t lastIbusFrameTime = 0;

int receiverCH5 = 1000;
int receiverLeft = 0;
int receiverRight = 0;

// Host drive
int hostLeft = 0;
int hostRight = 0;

uint32_t lastHostDriveTime = 0;
bool hostDriveReceived = false;

// Motor state
int currentLeft = 0;
int currentRight = 0;

// Serial
String serialInput = "";

// Mechanism
bool mechanismBusy = false;

uint32_t activeActionSequence = 0;
String activeActionName = "";

uint32_t mechanismStartTime = 0;

// Last completed action cache
bool completedActionAvailable = false;
uint32_t lastCompletedActionSequence = 0;
String lastCompletedActionName = "";

// Telemetry
uint32_t lastTelemetryTime = 0;


// ============================================================
// LEDC PWM COMPATIBILITY
// ============================================================

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3

void initializePWM() {

  for (int i = 0; i < 4; i++) {

    bool attached = ledcAttach(
      MOTOR_PWM_PINS[i],
      PWM_FREQUENCY,
      PWM_RESOLUTION
    );

    if (!attached) {
      Serial.printf(
        "[PWM] Failed to attach GPIO %u\n",
        MOTOR_PWM_PINS[i]
      );
    }

    ledcWrite(MOTOR_PWM_PINS[i], 0);
  }
}

void writePWM(uint8_t motor, uint8_t duty) {

  ledcWrite(
    MOTOR_PWM_PINS[motor],
    duty
  );
}

#else

static const uint8_t PWM_CHANNELS[4] = {
  0, 1, 2, 3
};

void initializePWM() {

  for (int i = 0; i < 4; i++) {

    ledcSetup(
      PWM_CHANNELS[i],
      PWM_FREQUENCY,
      PWM_RESOLUTION
    );

    ledcAttachPin(
      MOTOR_PWM_PINS[i],
      PWM_CHANNELS[i]
    );

    ledcWrite(PWM_CHANNELS[i], 0);
  }
}

void writePWM(uint8_t motor, uint8_t duty) {

  ledcWrite(
    PWM_CHANNELS[motor],
    duty
  );
}

#endif


// ============================================================
// MOTOR CONTROL
// ============================================================

void stopOneMotor(uint8_t motor) {

  writePWM(motor, 0);

  digitalWrite(
    MOTOR_DIR_PINS[motor],
    LOW
  );
}


void setOneMotor(uint8_t motor, int command) {

  command = constrain(command, -PWM_MAX, PWM_MAX);

  if (MOTOR_INVERT[motor]) {
    command = -command;
  }

  if (command == 0) {
    stopOneMotor(motor);
    return;
  }

  bool direction = command > 0;

  digitalWrite(
    MOTOR_DIR_PINS[motor],
    direction ? HIGH : LOW
  );

  writePWM(
    motor,
    (uint8_t)abs(command)
  );
}


void stopMotors() {

  for (int i = 0; i < 4; i++) {
    stopOneMotor(i);
  }

  currentLeft = 0;
  currentRight = 0;
}


void driveMotors(int left, int right) {

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  // Left side: front + rear
  setOneMotor(MOTOR_FL, left);
  setOneMotor(MOTOR_RL, left);

  // Right side: front + rear
  setOneMotor(MOTOR_FR, right);
  setOneMotor(MOTOR_RR, right);

  currentLeft = left;
  currentRight = right;
}


// ============================================================
// iBUS FRAME VALIDATION
// ============================================================

bool validateIBUSFrame(const uint8_t *frame) {

  if (frame[0] != 0x20 || frame[1] != 0x40) {
    return false;
  }

  uint16_t calculatedChecksum = 0xFFFF;

  for (int i = 0; i < 30; i++) {
    calculatedChecksum -= frame[i];
  }

  uint16_t receivedChecksum =
    (uint16_t)frame[30] |
    ((uint16_t)frame[31] << 8);

  return calculatedChecksum == receivedChecksum;
}


// ============================================================
// CHANNEL CONVERSION
// ============================================================

int channelToCommand(uint16_t channelValue) {

  int value = constrain(
    (int)channelValue,
    1000,
    2000
  );

  int offset = value - 1500;

  // Deadband around stick center.
  const int DEAD_BAND = 25;

  if (abs(offset) <= DEAD_BAND) {
    return 0;
  }

  if (offset > 0) {
    offset -= DEAD_BAND;
  }
  else {
    offset += DEAD_BAND;
  }

  int result = map(
    offset,
    -475,
    475,
    -255,
    255
  );

  return constrain(result, -255, 255);
}


// ============================================================
// DIFFERENTIAL DRIVE MIXING
// ============================================================

void calculateReceiverCommands() {

  int steering = channelToCommand(
    ibusChannels[CH_STEERING]
  );

  int throttle = channelToCommand(
    ibusChannels[CH_THROTTLE]
  );

  // Positive steering means turn right.
  int left = throttle + steering;
  int right = throttle - steering;

  int maximum = max(
    abs(left),
    abs(right)
  );

  // Preserve the ratio while limiting output.
  if (maximum > 255) {

    left = (left * 255) / maximum;
    right = (right * 255) / maximum;
  }

  receiverLeft = constrain(left, -255, 255);
  receiverRight = constrain(right, -255, 255);
}


// ============================================================
// ACCEPT VALID iBUS FRAME
// ============================================================

void acceptIBUSFrame(const uint8_t *frame) {

  for (int i = 0; i < IBUS_CHANNEL_COUNT; i++) {

    uint8_t offset = 2 + (i * 2);

    ibusChannels[i] =
      (uint16_t)frame[offset] |
      ((uint16_t)frame[offset + 1] << 8);
  }

  // Basic sanity check on primary channels.
  for (int i = 0; i < 5; i++) {

    if (
      ibusChannels[i] < 750 ||
      ibusChannels[i] > 2250
    ) {
      receiverValid = false;
      return;
    }
  }

  receiverValid = true;

  lastIbusFrameTime = millis();

  receiverCH5 = ibusChannels[CH_OVERRIDE];

  calculateReceiverCommands();
}


// ============================================================
// NON-BLOCKING iBUS READER
// ============================================================

void readIBUS() {

  while (Serial2.available() > 0) {

    uint8_t value = Serial2.read();

    if (ibusFrameIndex == 0) {

      if (value == 0x20) {
        ibusFrame[ibusFrameIndex++] = value;
      }

      continue;
    }

    if (ibusFrameIndex == 1) {

      if (value == 0x40) {

        ibusFrame[ibusFrameIndex++] = value;

      }
      else if (value == 0x20) {

        ibusFrame[0] = 0x20;
        ibusFrameIndex = 1;

      }
      else {

        ibusFrameIndex = 0;
      }

      continue;
    }

    ibusFrame[ibusFrameIndex++] = value;

    if (ibusFrameIndex >= 32) {

      if (validateIBUSFrame(ibusFrame)) {
        acceptIBUSFrame(ibusFrame);
      }

      ibusFrameIndex = 0;
    }
  }

  // Receiver failsafe.
  if (
    receiverValid &&
    millis() - lastIbusFrameTime > IBUS_TIMEOUT_MS
  ) {

    receiverValid = false;

    receiverLeft = 0;
    receiverRight = 0;

    Serial.println("[SAFETY] IBUS_FAILSAFE");
  }
}


// ============================================================
// MECHANISM HOOKS
// ============================================================
//
// Replace these functions with your actual actuator logic.
//
// They must be NON-BLOCKING.
// Do not use long delay() calls.
//
// start...Action():
//   Start the actuator sequence and return true.
//
// mechanismActionComplete():
//   Return true only after the physical operation finishes.
//
// stopMechanismAction():
//   Immediately stop the mechanism on timeout/fault.
// ============================================================

bool startExcavationAction() {

  if (!MECHANISM_ACTIONS_ENABLED) {
    return false;
  }

  // TODO:
  // Start the real excavation actuator sequence here.

  return false;
}


bool startDumpAction() {

  if (!MECHANISM_ACTIONS_ENABLED) {
    return false;
  }

  // TODO:
  // Start the real dumping actuator sequence here.

  return false;
}


bool mechanismActionComplete() {

  // TODO:
  // Return true when the actual actuator sequence finishes.

  return false;
}


void stopMechanismAction() {

  // TODO:
  // Immediately stop all mechanism actuators.
}


// ============================================================
// SERIAL OUTPUT
// ============================================================

void sendLine(const String &message) {

  Serial.println(message);
}


// ============================================================
// PARSE INTEGER SAFELY
// ============================================================

bool parseInteger(
  const String &value,
  long &result
) {

  if (value.length() == 0) {
    return false;
  }

  char *endPointer = nullptr;

  result = strtol(
    value.c_str(),
    &endPointer,
    10
  );

  return (
    endPointer != value.c_str() &&
    *endPointer == '\0'
  );
}


// ============================================================
// ACTION START
// ============================================================

void handleAction(
  uint32_t sequence,
  const String &action
) {

  // Reject actions while receiver is in manual override.
  if (
    receiverValid &&
    receiverCH5 > MANUAL_OVERRIDE_THRESHOLD
  ) {

    sendLine(
      "NACK," + String(sequence) +
      ",MANUAL_OVERRIDE_ACTIVE"
    );

    return;
  }

  if (!receiverValid) {

    sendLine(
      "NACK," + String(sequence) +
      ",RC_FAILSAFE"
    );

    return;
  }

  // Duplicate of the currently running action.
  if (
    mechanismBusy &&
    sequence == activeActionSequence &&
    action == activeActionName
  ) {

    sendLine(
      "ACK," + String(sequence) + "," + action
    );

    return;
  }

  // Duplicate of the last completed action.
  if (
    completedActionAvailable &&
    sequence == lastCompletedActionSequence &&
    action == lastCompletedActionName
  ) {

    sendLine(
      "ACK," + String(sequence) + "," + action
    );

    sendLine(
      "DONE," + String(sequence) + "," + action
    );

    return;
  }

  // Do not overlap mechanism operations.
  if (mechanismBusy) {

    sendLine(
      "NACK," + String(sequence) +
      ",BUSY"
    );

    return;
  }

  if (!MECHANISM_ACTIONS_ENABLED) {

    sendLine(
      "NACK," + String(sequence) +
      ",ACTUATOR_NOT_CONFIGURED"
    );

    return;
  }

  bool started = false;

  if (action == "EXCAVATE") {

    started = startExcavationAction();

  }
  else if (action == "DUMP") {

    started = startDumpAction();

  }
  else {

    sendLine(
      "NACK," + String(sequence) +
      ",UNKNOWN_ACTION"
    );

    return;
  }

  if (!started) {

    sendLine(
      "NACK," + String(sequence) +
      ",ACTUATOR_NOT_READY"
    );

    return;
  }

  activeActionSequence = sequence;
  activeActionName = action;

  mechanismBusy = true;
  mechanismStartTime = millis();

  stopMotors();

  sendLine(
    "ACK," + String(sequence) + "," + action
  );
}


// ============================================================
// ACTION UPDATE
// ============================================================

void updateMechanismAction() {

  if (!mechanismBusy) {
    return;
  }

  // Stop drive motors throughout mechanism operation.
  stopMotors();

  // Mechanism timeout.
  if (
    millis() - mechanismStartTime >
    MECHANISM_TIMEOUT_MS
  ) {

    stopMechanismAction();

    sendLine(
      "NACK," +
      String(activeActionSequence) +
      ",MECHANISM_TIMEOUT"
    );

    mechanismBusy = false;
    activeActionName = "";

    return;
  }

  if (mechanismActionComplete()) {

    // Cache the completed operation before clearing it.
    lastCompletedActionSequence =
      activeActionSequence;

    lastCompletedActionName =
      activeActionName;

    completedActionAvailable = true;

    sendLine(
      "DONE," +
      String(activeActionSequence) +
      "," +
      activeActionName
    );

    mechanismBusy = false;
    activeActionName = "";
  }
}


// ============================================================
// SERIAL COMMAND HANDLER
// ============================================================

void processSerialCommand(String line) {

  line.trim();

  if (line.length() == 0) {
    return;
  }

  // ----------------------------------------------------------
  // HELLO
  // ----------------------------------------------------------

  if (line == "HELLO,1") {

    sendLine("HELLO_ACK,1,ESP32_ROVER,1");

    return;
  }

  // Backward compatibility with previous Python discovery.
  if (line == "IDENT?") {

    sendLine("ID:MOTOR");

    return;
  }

  // ----------------------------------------------------------
  // PING
  // ----------------------------------------------------------

  if (line.startsWith("PING,")) {

    String sequence = line.substring(5);

    if (sequence.length() > 0) {
      sendLine("PONG," + sequence);
    }

    return;
  }

  // ----------------------------------------------------------
  // DRIVE,sequence,left,right
  // ----------------------------------------------------------

  if (line.startsWith("DRIVE,")) {

    int first = line.indexOf(',');
    int second = line.indexOf(',', first + 1);
    int third = line.indexOf(',', second + 1);

    if (
      first < 0 ||
      second < 0 ||
      third < 0
    ) {
      return;
    }

    String sequenceText =
      line.substring(first + 1, second);

    String leftText =
      line.substring(second + 1, third);

    String rightText =
      line.substring(third + 1);

    long sequence;
    long left;
    long right;

    if (
      !parseInteger(sequenceText, sequence) ||
      !parseInteger(leftText, left) ||
      !parseInteger(rightText, right)
    ) {
      return;
    }

    if (
      left < -255 || left > 255 ||
      right < -255 || right > 255
    ) {
      return;
    }

    // Do not accept laptop drive while mechanism is active.
    if (mechanismBusy) {
      return;
    }

    // Manual override always wins.
    if (
      receiverValid &&
      receiverCH5 > MANUAL_OVERRIDE_THRESHOLD
    ) {
      return;
    }

    hostLeft = (int)left;
    hostRight = (int)right;

    lastHostDriveTime = millis();
    hostDriveReceived = true;

    return;
  }

  // ----------------------------------------------------------
  // STOP,sequence
  // ----------------------------------------------------------

  if (line.startsWith("STOP,")) {

    if (
      !receiverValid ||
      receiverCH5 <= MANUAL_OVERRIDE_THRESHOLD
    ) {

      hostLeft = 0;
      hostRight = 0;

      lastHostDriveTime = millis();
      hostDriveReceived = true;

      stopMotors();
    }

    return;
  }

  // ----------------------------------------------------------
  // ACTION,sequence,EXCAVATE / DUMP
  // ----------------------------------------------------------

  if (line.startsWith("ACTION,")) {

    int first = line.indexOf(',');
    int second = line.indexOf(',', first + 1);

    if (first < 0 || second < 0) {
      return;
    }

    String sequenceText =
      line.substring(first + 1, second);

    String action =
      line.substring(second + 1);

    action.trim();

    long sequence;

    if (
      !parseInteger(sequenceText, sequence) ||
      sequence < 0 ||
      sequence > 0xFFFFFFFF
    ) {
      return;
    }

    handleAction(
      (uint32_t)sequence,
      action
    );

    return;
  }
}


// ============================================================
// NON-BLOCKING USB SERIAL READER
// ============================================================

void readHostSerial() {

  while (Serial.available() > 0) {

    char c = (char)Serial.read();

    if (c == '\n') {

      processSerialCommand(serialInput);

      serialInput = "";
    }
    else if (c != '\r') {

      if (serialInput.length() < 120) {
        serialInput += c;
      }
      else {
        // Discard malformed/oversized command.
        serialInput = "";
      }
    }
  }
}


// ============================================================
// SEND RECEIVER TELEMETRY TO PYTHON
// ============================================================

void sendReceiverTelemetry() {

  if (
    millis() - lastTelemetryTime <
    RC_TELEMETRY_INTERVAL_MS
  ) {
    return;
  }

  lastTelemetryTime = millis();

  if (!receiverValid) {

    sendLine("RC,0,0,0");

    return;
  }

  sendLine(
    "RC," +
    String(receiverCH5) + "," +
    String(receiverLeft) + "," +
    String(receiverRight)
  );
}


// ============================================================
// DRIVE SOURCE SELECTOR
// ============================================================

void updateDriveSource() {

  // No drive while excavation/dump mechanism is active.
  if (mechanismBusy) {

    stopMotors();

    return;
  }

  // Never drive without fresh receiver frames.
  if (!receiverValid) {

    stopMotors();

    return;
  }

  // ----------------------------------------------------------
  // MANUAL MODE
  // ----------------------------------------------------------

  if (
    receiverCH5 > MANUAL_OVERRIDE_THRESHOLD
  ) {

    driveMotors(
      receiverLeft,
      receiverRight
    );

    return;
  }

  // ----------------------------------------------------------
  // AUTONOMOUS MODE
  // ----------------------------------------------------------

  if (!hostDriveReceived) {

    stopMotors();

    return;
  }

  if (
    millis() - lastHostDriveTime >
    HOST_DRIVE_TIMEOUT_MS
  ) {

    hostLeft = 0;
    hostRight = 0;

    stopMotors();

    return;
  }

  driveMotors(
    hostLeft,
    hostRight
  );
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  // Configure motor directions before enabling PWM.
  for (int i = 0; i < 4; i++) {

    pinMode(
      MOTOR_DIR_PINS[i],
      OUTPUT
    );

    digitalWrite(
      MOTOR_DIR_PINS[i],
      LOW
    );
  }

  initializePWM();

  stopMotors();

  // USB serial connection to Python.
  Serial.begin(USB_BAUD);

  // iBUS receiver: RX only on GPIO13.
  Serial2.begin(
    IBUS_BAUD,
    SERIAL_8N1,
    IBUS_RX_PIN,
    -1
  );

  serialInput.reserve(128);

  Serial.println();
  Serial.println("================================");
  Serial.println("ESP32 ROVER CONTROLLER");
  Serial.println("================================");

  Serial.println("BOARD=ESP32_WROOM_32");
  Serial.println("IMU_TYPE=0");
  Serial.println("IBUS_RX=GPIO13");
  Serial.println("IBUS_BAUD=115200");

  Serial.println("MOTOR_FL=PWM5_DIR17");
  Serial.println("MOTOR_FR=PWM16_DIR4");
  Serial.println("MOTOR_RL=PWM18_DIR12");
  Serial.println("MOTOR_RR=PWM21_DIR22");

  Serial.println("PWM_FREQ=20000");
  Serial.println("PWM_RESOLUTION=8");

  Serial.println("CONTROL_CH5_THRESHOLD=1500");
  Serial.println("HOST_TIMEOUT_MS=300");
  Serial.println("IBUS_TIMEOUT_MS=300");

  if (MECHANISM_ACTIONS_ENABLED) {
    Serial.println("MECHANISM_ACTIONS=ENABLED");
  }
  else {
    Serial.println("MECHANISM_ACTIONS=NOT_CONFIGURED");
  }

  Serial.println("IMU_DISABLED");
  Serial.println("MOTOR_CONTROLLER_READY");

  Serial.println("Waiting for iBUS receiver...");
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // 1. Read receiver.
  readIBUS();

  // 2. Read Python commands.
  readHostSerial();

  // 3. Update mechanism state.
  updateMechanismAction();

  // 4. Select manual or autonomous drive.
  updateDriveSource();

  // 5. Send receiver telemetry to Python.
  sendReceiverTelemetry();

  // No delay().
  // Keep this loop non-blocking for watchdog stability.
}
