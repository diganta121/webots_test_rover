
#include <Arduino.h>

// ============================================================
// ESP32 DEVKIT V1 - ESP32-WROOM-32
// FOUR MOTOR RC CONTROLLER
// FlySky FS-iA10B receiver using iBUS
// No IMU
// ============================================================

// -------------------- CONFIGURATION -------------------------

#define IMU_TYPE 0

#define IBUS_RX_PIN 13
#define IBUS_BAUD   115200

#define PWM_MAX       255
#define PWM_FREQUENCY 20000

// Receiver channel numbers are zero-indexed here.
// CH1 = index 0, CH2 = index 1.
#define CH_STEERING 0
#define CH_THROTTLE 1

#define CHANNEL_CENTER 1500
#define CHANNEL_MIN    1000
#define CHANNEL_MAX    2000

#define DEAD_BAND 30

// Stop motors if no valid iBUS frame arrives.
#define IBUS_TIMEOUT_MS 300

// Set true to invert an individual motor's direction.
bool invertMotor[4] = {
  false,  // Front Left
  false,  // Front Right
  false,  // Rear Left
  false   // Rear Right
};

// -------------------- MOTOR PIN MAP ------------------------

// Motor order:
// 0 = Front Left
// 1 = Front Right
// 2 = Rear Left
// 3 = Rear Right

const uint8_t motorPWM[4] = {
  5, 16, 18, 21
};

const uint8_t motorDIR[4] = {
  17, 4, 12, 22
};

// -------------------- MOTOR STATE ---------------------------

int leftCommand  = 0;
int rightCommand = 0;

bool motorsStopped = true;

// -------------------- IBUS STATE ----------------------------

HardwareSerial IBusSerial(2);

uint8_t ibusFrame[32];
uint8_t ibusIndex = 0;

uint16_t channels[14];

bool haveValidFrame = false;

unsigned long lastValidFrameTime = 0;
unsigned long lastDebugTime = 0;

// -------------------- USB DEBUG STATE -----------------------

char usbBuffer[40];
uint8_t usbIndex = 0;

// ============================================================
// MOTOR INITIALIZATION
// ============================================================

void initializeMotors() {

  for (int i = 0; i < 4; i++) {

    pinMode(motorPWM[i], OUTPUT);
    pinMode(motorDIR[i], OUTPUT);

    digitalWrite(motorDIR[i], LOW);
    analogWrite(motorPWM[i], 0);
  }

}

// ============================================================
// SET INDIVIDUAL MOTOR
// ============================================================

void setMotor(uint8_t motor, int speed) {

  if (motor >= 4) {
    return;
  }

  speed = constrain(speed, -PWM_MAX, PWM_MAX);

  if (invertMotor[motor]) {
    speed = -speed;
  }

  if (speed == 0) {

    analogWrite(motorPWM[motor], 0);

    return;
  }

  digitalWrite(
    motorDIR[motor],
    speed > 0 ? HIGH : LOW
  );

  analogWrite(
    motorPWM[motor],
    abs(speed)
  );

}

// ============================================================
// SET FOUR MOTORS USING DIFFERENTIAL DRIVE
// ============================================================

void driveMotors(int left, int right) {

  left = constrain(left, -PWM_MAX, PWM_MAX);
  right = constrain(right, -PWM_MAX, PWM_MAX);

  leftCommand = left;
  rightCommand = right;

  // Left side
  setMotor(0, left);   // Front Left
  setMotor(2, left);   // Rear Left

  // Right side
  setMotor(1, right);  // Front Right
  setMotor(3, right);  // Rear Right

}

// ============================================================
// STOP ALL MOTORS
// ============================================================

void stopMotors() {

  for (int i = 0; i < 4; i++) {
    analogWrite(motorPWM[i], 0);
  }

  leftCommand = 0;
  rightCommand = 0;

  motorsStopped = true;

}

// ============================================================
// CONVERT RECEIVER VALUE TO SIGNED MOTOR COMMAND
// ============================================================

int channelToCommand(uint16_t value) {

  int difference = (int)value - CHANNEL_CENTER;

  if (abs(difference) <= DEAD_BAND) {
    return 0;
  }

  if (difference > 0) {
    difference -= DEAD_BAND;
  } else {
    difference += DEAD_BAND;
  }

  int usableRange = 500 - DEAD_BAND;

  int command = (difference * PWM_MAX) / usableRange;

  return constrain(command, -PWM_MAX, PWM_MAX);

}

// ============================================================
// APPLY RECEIVER CONTROL
// ============================================================

void applyReceiverControl() {

  int steering = channelToCommand(
    channels[CH_STEERING]
  );

  int throttle = channelToCommand(
    channels[CH_THROTTLE]
  );

  // Differential steering mix
  int left  = throttle + steering;
  int right = throttle - steering;

  // Normalize if either side exceeds the PWM range.
  int maximum = max(abs(left), abs(right));

  if (maximum > PWM_MAX) {

    left = (left * PWM_MAX) / maximum;
    right = (right * PWM_MAX) / maximum;

  }

  driveMotors(left, right);

  motorsStopped = false;

}

// ============================================================
// VALIDATE IBUS FRAME CHECKSUM
// ============================================================

bool validateIbusFrame() {

  if (ibusFrame[0] != 0x20 || ibusFrame[1] != 0x40) {
    return false;
  }

  uint16_t checksum = 0xFFFF;

  for (int i = 0; i < 30; i++) {
    checksum -= ibusFrame[i];
  }

  uint16_t receivedChecksum =
    (uint16_t)ibusFrame[30] |
    ((uint16_t)ibusFrame[31] << 8);

  return checksum == receivedChecksum;

}

// ============================================================
// EXTRACT CHANNEL DATA
// ============================================================

bool extractIbusChannels() {

  for (int i = 0; i < 14; i++) {

    channels[i] =
      (uint16_t)ibusFrame[2 + i * 2] |
      ((uint16_t)ibusFrame[3 + i * 2] << 8);

  }

  // Validate the channels used for driving.
  uint16_t throttle = channels[CH_THROTTLE];
  uint16_t steering = channels[CH_STEERING];

  if (
    throttle < 900 || throttle > 2100 ||
    steering < 900 || steering > 2100
  ) {
    return false;
  }

  return true;

}

// ============================================================
// PROCESS A COMPLETE IBUS FRAME
// ============================================================

void processIbusFrame() {

  if (!validateIbusFrame()) {
    return;
  }

  if (!extractIbusChannels()) {
    return;
  }

  lastValidFrameTime = millis();

  haveValidFrame = true;

  applyReceiverControl();

}

// ============================================================
// NON-BLOCKING IBUS RECEIVER
// ============================================================

void readIbus() {

  while (IBusSerial.available() > 0) {

    uint8_t incoming = IBusSerial.read();

    // First byte: frame length
    if (ibusIndex == 0) {

      if (incoming == 0x20) {

        ibusFrame[ibusIndex++] = incoming;

      }

      continue;
    }

    // Second byte: frame type
    if (ibusIndex == 1) {

      if (incoming == 0x40) {

        ibusFrame[ibusIndex++] = incoming;

      } else if (incoming == 0x20) {

        // Possible new frame start
        ibusFrame[0] = incoming;
        ibusIndex = 1;

      } else {

        ibusIndex = 0;

      }

      continue;
    }

    // Remaining frame bytes
    ibusFrame[ibusIndex++] = incoming;

    if (ibusIndex >= 32) {

      processIbusFrame();

      ibusIndex = 0;

    }

  }

}

// ============================================================
// USB SERIAL DIAGNOSTICS
// ============================================================

void processUSBCommand(char *command) {

  if (strcmp(command, "IDENT?") == 0) {

    Serial.println("ID:MOTOR");

  }

  else if (strcmp(command, "STATUS?") == 0) {

    Serial.print("IBUS:");

    Serial.print(
      haveValidFrame &&
      (millis() - lastValidFrameTime < IBUS_TIMEOUT_MS)
      ? "CONNECTED"
      : "LOST"
    );

    Serial.print(" LEFT:");
    Serial.print(leftCommand);

    Serial.print(" RIGHT:");
    Serial.println(rightCommand);

  }

}

// ============================================================
// NON-BLOCKING USB COMMAND READER
// ============================================================

void readUSBCommands() {

  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == '\n') {

      usbBuffer[usbIndex] = '\0';

      processUSBCommand(usbBuffer);

      usbIndex = 0;

    }

    else if (c != '\r') {

      if (usbIndex < sizeof(usbBuffer) - 1) {

        usbBuffer[usbIndex++] = c;

      } else {

        usbIndex = 0;

      }

    }

  }

}

// ============================================================
// DEBUG OUTPUT
// ============================================================

void printDebug() {

  if (millis() - lastDebugTime < 500) {
    return;
  }

  lastDebugTime = millis();

  bool receiverConnected =
    haveValidFrame &&
    (millis() - lastValidFrameTime < IBUS_TIMEOUT_MS);

  Serial.print("IBUS:");

  Serial.print(receiverConnected ? "OK" : "LOST");

  Serial.print(" CH1:");
  Serial.print(channels[CH_STEERING]);

  Serial.print(" CH2:");
  Serial.print(channels[CH_THROTTLE]);

  Serial.print(" LEFT:");
  Serial.print(leftCommand);

  Serial.print(" RIGHT:");
  Serial.print(rightCommand);

  Serial.print(" | IMU:DISABLED");

  Serial.println();

}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  delay(300);

  Serial.println();
  Serial.println("==============================");
  Serial.println("ESP32 FOUR MOTOR CONTROLLER");
  Serial.println("BOARD: ESP32-WROOM-32");
  Serial.println("IMU: DISABLED");
  Serial.println("RECEIVER: FLYSKY IBUS");
  Serial.println("==============================");

  // Initialize motor outputs first.
  initializeMotors();

  stopMotors();

  Serial.println("MOTOR GPIO INITIALIZATION OK");

  // Start UART2 for receiver input.
  IBusSerial.begin(
    IBUS_BAUD,
    SERIAL_8N1,
    IBUS_RX_PIN,
    -1
  );

  Serial.println("IBUS UART INITIALIZED");

  Serial.println("WAITING FOR RECEIVER...");

}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // Read receiver frames
  readIbus();

  // Read USB diagnostic commands
  readUSBCommands();

  // Receiver failsafe
  bool receiverTimedOut =
    !haveValidFrame ||
    (millis() - lastValidFrameTime > IBUS_TIMEOUT_MS);

  if (receiverTimedOut) {

    if (!motorsStopped) {

      stopMotors();

      Serial.println("FAILSAFE: IBUS SIGNAL LOST");

    }

  }

  // Debug information
  printDebug();

}
