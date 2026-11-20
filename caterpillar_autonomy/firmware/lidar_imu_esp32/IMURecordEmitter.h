/*
  Additive BNO055 IMU record helper for the existing LiDAR ESP32 sketch.
  Merge this into the same MCU that emits the original LiDAR records so `micros()` is shared.
  Existing LiDAR records are not modified. Call imuRecordBegin() in setup and
  imuRecordService() on every loop pass. Install Adafruit_BNO055 + Adafruit_Sensor.

  The last four CSV fields are BNO055 calibration levels (sys,gyro,accel,mag),
  not angular velocity or acceleration vectors. OPERATION_MODE_IMUPLUS avoids
  magnetometer heading; validate this mode and quaternion frame on the bench.
*/
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

static Adafruit_BNO055 autonomyBno(55, 0x28, &Wire);
static uint32_t autonomyLastImuUs = 0;
static bool autonomyImuReady = false;

inline bool imuRecordBegin() {
  autonomyImuReady = autonomyBno.begin();
  if (!autonomyImuReady) return false;
  delay(50);
  autonomyBno.setMode(Adafruit_BNO055::OPERATION_MODE_IMUPLUS);
  delay(30);
  autonomyLastImuUs = micros();
  return true;
}

inline void imuRecordService() {
  if (!autonomyImuReady) return;
  uint32_t now = micros();
  if ((uint32_t)(now - autonomyLastImuUs) < 20000UL) return; // 50 Hz
  autonomyLastImuUs = now;
  imu::Quaternion q = autonomyBno.getQuat();
  uint8_t sys=0, gyro=0, accel=0, mag=0;
  autonomyBno.getCalibration(&sys, &gyro, &accel, &mag);
  // Use this same MCU's micros() timestamp, shared with LiDAR records.
  Serial.printf("IMU,%lu,%.6f,%.6f,%.6f,%.6f,%u,%u,%u,%u\n",
    (unsigned long)now, q.w(), q.x(), q.y(), q.z(), sys, gyro, accel, mag);
}
