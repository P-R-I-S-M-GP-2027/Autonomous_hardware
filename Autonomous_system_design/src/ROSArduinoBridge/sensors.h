#pragma once
#include <Wire.h>
#include <VL53L0X.h>

#define I2C_SDA 12
#define I2C_SCL 13

#define TRIG_1 6
#define ECHO_1 7
#define TRIG_2 4
#define ECHO_2 5
#define TRIG_3 10
#define ECHO_3 11

VL53L0X tof;
bool tof_ok = false;

const uint8_t MPU_ADDR = 0x68;
bool imu_ok = false;
float gyro_z_bias = 0.0f;
float yaw_rad = 0.0f;
float gz_rads = 0.0f;
unsigned long last_imu_us = 0;

float tof_m = -1.0f;
float us_m[3] = {-1.0f, -1.0f, -1.0f};
uint8_t next_us = 0;

inline bool initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); Wire.write(0x00); // +/-250 deg/s
  Wire.endTransmission(true);

  long sum = 0;
  int count = 0;
  for (int i = 0; i < 300; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47);
    if (Wire.endTransmission(false) == 0 &&
        Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true) == 2) {
      int16_t raw = (Wire.read() << 8) | Wire.read();
      sum += raw;
      count++;
    }
    delay(2);
  }
  if (count < 50) return false;
  gyro_z_bias = (float)sum / count;
  last_imu_us = micros();
  return true;
}

inline void initSensors() {
  pinMode(TRIG_1, OUTPUT); pinMode(ECHO_1, INPUT);
  pinMode(TRIG_2, OUTPUT); pinMode(ECHO_2, INPUT);
  pinMode(TRIG_3, OUTPUT); pinMode(ECHO_3, INPUT);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  imu_ok = initMPU6050();

  tof.setTimeout(50);
  if (tof.init()) {
    tof.startContinuous(30);
    tof_ok = true;
  }
}

inline void updateIMU() {
  if (!imu_ok) return;
  unsigned long now_us = micros();
  float dt = (now_us - last_imu_us) * 1e-6f;
  last_imu_us = now_us;
  if (dt <= 0.0f || dt > 0.2f) return;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true) == 2) {
    int16_t raw = (Wire.read() << 8) | Wire.read();
    float dps = ((float)raw - gyro_z_bias) / 131.0f;
    if (fabs(dps) < 0.3f) dps = 0.0f;
    gz_rads = dps * (PI / 180.0f);
    yaw_rad += gz_rads * dt;
    while (yaw_rad > PI)  yaw_rad -= 2.0f * PI;
    while (yaw_rad < -PI) yaw_rad += 2.0f * PI;
  }
}

inline float readUltrasonicM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long dur = pulseIn(echoPin, HIGH, 12000); // ~2.0m max
  if (dur == 0) return -1.0f;
  float dist = (dur * 0.000343f) * 0.5f;
  return (dist >= 0.03f && dist <= 2.0f) ? dist : -1.0f;
}

inline void updateRangeSensors() {
  const int trigs[3] = {TRIG_1, TRIG_2, TRIG_3};
  const int echos[3] = {ECHO_1, ECHO_2, ECHO_3};
  us_m[next_us] = readUltrasonicM(trigs[next_us], echos[next_us]);
  next_us = (next_us + 1) % 3;

  if (tof_ok) {
    uint16_t mm = tof.readRangeContinuousMillimeters();
    tof_m = (!tof.timeoutOccurred() && mm > 30 && mm < 2000) ? (mm * 0.001f) : -1.0f;
  }
}
