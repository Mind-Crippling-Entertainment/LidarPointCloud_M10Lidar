/*
 * BNO055 Serial Bridge for LeiShen M10 LiDAR Point Cloud Viewer
 *
 * Streams fused 9-DOF BNO055 quaternions + calibration status over USB serial
 * at 115200 bps in the CSV format expected by m10_lidar_viewer:
 *   QUAT,<w>,<x>,<y>,<z>,<cal_sys>,<cal_gyro>,<cal_accel>,<cal_mag>
 *
 * Required Arduino Library (install via Arduino Library Manager):
 *   - "Adafruit BNO055" (and its dependency "Adafruit Unified Sensor")
 *
 * I2C Wiring (keep PS0 = GND and PS1 = GND on the BNO055 breakout):
 *   BNO055 VIN  -> 3.3V (or 5V on Adafruit breakout with onboard regulator)
 *   BNO055 GND  -> GND
 *   BNO055 SDA  -> Arduino Uno/Nano: A4  | ESP32: GPIO 21 | Pico: GP4
 *   BNO055 SCL  -> Arduino Uno/Nano: A5  | ESP32: GPIO 22 | Pico: GP5
 *
 * Mounting tip:
 *   Mount the BNO055 rigidly to the M10 LiDAR base so its +X axis points along
 *   the LiDAR's 0-degree direction and +Z points straight up.
 */

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

static constexpr unsigned long kBaudRate = 115200;
static constexpr unsigned long kSampleIntervalMs = 10; // 100 Hz

// Default I2C address is 0x28 (use 0x29 if ADR pin is pulled HIGH)
Adafruit_BNO055 bno(55, 0x28, &Wire);
unsigned long last_sample_ms = 0;

void setup() {
  Serial.begin(kBaudRate);
  while (!Serial) {
    delay(10);
  }

  if (!bno.begin(OPERATION_MODE_NDOF)) {
    Serial.println("# ERROR: BNO055 not detected on I2C (0x28). Check wiring/address.");
    while (true) {
      delay(1000);
    }
  }

  delay(200);
  bno.setExtCrystalUse(true);
  Serial.println("# BNO055 Serial Bridge ready (NDOF 100 Hz)");
}

void loop() {
  const unsigned long now = millis();
  if (now - last_sample_ms < kSampleIntervalMs) {
    return;
  }
  last_sample_ms = now;

  const imu::Quaternion q = bno.getQuat();
  uint8_t cal_sys = 0, cal_gyro = 0, cal_accel = 0, cal_mag = 0;
  bno.getCalibration(&cal_sys, &cal_gyro, &cal_accel, &cal_mag);

  Serial.print("QUAT,");
  Serial.print(q.w(), 6);
  Serial.print(',');
  Serial.print(q.x(), 6);
  Serial.print(',');
  Serial.print(q.y(), 6);
  Serial.print(',');
  Serial.print(q.z(), 6);
  Serial.print(',');
  Serial.print(cal_sys);
  Serial.print(',');
  Serial.print(cal_gyro);
  Serial.print(',');
  Serial.print(cal_accel);
  Serial.print(',');
  Serial.println(cal_mag);
}
