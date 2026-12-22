/*
 * ============================================================
 *  sensors.h: الحساسات كلها، ومفيش حاجة فيهم بتوقّف الـ ESP32
 * ============================================================
 *  - 3 ultrasonic: بالـ interrupts، واحد ورا التاني
 *  - VL53L0X: بنسأله كل 10ms "القراية جاهزة؟"
 *  - MPU6050: الـ yaw من الـ gyro Z بس، مع معايرة وفلتر
 *
 *  ليه مهم ميوقّفش؟ لأن الـ Pi بيبعت e و m 50 مرة في الثانية،
 *  ولو الرد اتأخر، edges_base هيفتكر إن الاتصال وقع.
 * ============================================================
 */
#pragma once
#include <Wire.h>
#include <VL53L0X.h>
#include "driver/gpio.h"

// ==================================================================
//  Ultrasonic
// ==================================================================
struct Sonar {
  uint8_t trig, echo;
  volatile uint32_t riseUs;
  volatile uint32_t widthUs;
  volatile bool done;
  float hist[3];      // آخر 3 قرايات للفلتر
  int histN;
  float cm;           // القراية بعد الفلتر (-1 = مفيش)
};

Sonar sonars[3] = {
  {TRIG_1, ECHO_1},
  {TRIG_2, ECHO_2},
  {TRIG_3, ECHO_3},
};

int      sonarCur = 0;
bool     sonarWaiting = false;
uint32_t sonarFiredUs = 0;
uint32_t sonarDoneUs = 0;

// بيشتغل لوحده كل ما بن الـ Echo يتغير
void IRAM_ATTR echoISR(void* arg) {
  Sonar* s = (Sonar*)arg;
  uint32_t now = micros();
  if (gpio_get_level((gpio_num_t)s->echo)) {
    s->riseUs = now;                // الصدى بدأ
  } else {
    s->widthUs = now - s->riseUs;   // الصدى خلص: ده طول النبضة
    s->done = true;
  }
}

// فلتر: الوسيط بتاع آخر 3 قرايات، بيشيل أي قراية شاذة
float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void pushReading(Sonar& s, float cm) {
  s.hist[s.histN % 3] = cm;
  s.histN++;
  if (cm < 0) { s.cm = -1; return; }      // مفيش صدى
  if (s.histN < 3) { s.cm = cm; return; }
  float a = s.hist[0], b = s.hist[1], c = s.hist[2];
  if (a < 0) a = cm;                       // القرايات الفاضية منحسبهاش
  if (b < 0) b = cm;
  if (c < 0) c = cm;
  s.cm = median3(a, b, c);
}

void fireSonar(int i) {
  Sonar& s = sonars[i];
  s.done = false;
  digitalWrite(s.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(s.trig, LOW);
  sonarFiredUs = micros();
  sonarWaiting = true;
}

void updateSonars() {
  uint32_t now = micros();
  if (sonarWaiting) {
    Sonar& s = sonars[sonarCur];
    bool finished = false;
    if (s.done) {
      float cm = s.widthUs * 0.0343f / 2.0f;
      if (cm < SONAR_MIN_CM || cm > SONAR_MAX_CM) cm = -1;
      pushReading(s, cm);
      finished = true;
    } else if (now - sonarFiredUs > SONAR_TIMEOUT_US) {
      pushReading(s, -1);                  // الصدى مرجعش
      finished = true;
    }
    if (finished) {
      sonarWaiting = false;
      sonarDoneUs = now;
      sonarCur = (sonarCur + 1) % 3;       // الحساس اللي بعده
    }
  } else if (now - sonarDoneUs >= SONAR_GAP_US) {
    fireSonar(sonarCur);
  }
}

// ==================================================================
//  VL53L0X
// ==================================================================
VL53L0X tof;
bool     tofOk = false;
int      tofMm = -1;
uint32_t lastTofPollMs = 0;

void updateTof() {
  if (!tofOk) return;
  if (millis() - lastTofPollMs < 10) return;
  lastTofPollMs = millis();
  // القراية جاهزة؟ لو لأ نرجع على طول
  if ((tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return;
  uint16_t mm = tof.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  tofMm = (mm >= 8000 || mm == 0) ? -1 : mm;
}

// ==================================================================
//  MPU6050 (yaw بس)
// ==================================================================
#define MPU_ADDR    0x68
#define GYRO_SCALE  65.5f          // +-500 deg/s
const uint32_t IMU_US = 1000000UL / IMU_HZ;

bool     mpuOk = false;
bool     gyroCalibrated = false;
float    gBiasZ = 0;
float    gz = 0;                   // deg/s بعد المعايرة
float    yaw = 0;                  // deg
uint32_t lastImuUs = 0;

// المعايرة بتتعمل في الخلفية من غير ما توقّف الـ ESP32
double   calSum = 0, calSq = 0;
int      calN = 0;

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// بنقرا سرعة الدوران حوالين المحور Z بس (2 bytes)
bool readGyroZ(float& out) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);                // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2) != 2) return false;
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  out = (int16_t)((hi << 8) | (lo & 0xFF)) / GYRO_SCALE;
  return true;
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x01);            // صحّي الحساس
  delay(100);
  mpuWrite(0x1A, 0x03);            // فلتر هاردوير حوالي 44 Hz
  mpuWrite(0x1B, 0x08);            // +-500 deg/s
  delay(50);
  return true;
}

// تبدأ معايرة جديدة (العربية لازم تبقى واقفة)
void startGyroCal() {
  gyroCalibrated = false;
  calSum = calSq = 0;
  calN = 0;
  gz = 0;
}

void zeroYaw() { yaw = 0; }

void updateImu() {
  if (!mpuOk) return;
  uint32_t now = micros();
  if (now - lastImuUs < IMU_US) return;
  float dt = (now - lastImuUs) / 1e6f;
  lastImuUs = now;

  float raw;
  if (!readGyroZ(raw)) return;

  // لسه بنعاير: نجمّع قرايات
  if (!gyroCalibrated) {
    calSum += raw; calSq += raw * raw; calN++;
    if (calN >= GYRO_CAL_SAMPLES) {
      float mean = calSum / calN;
      float var  = calSq / calN - mean * mean;
      if (var > GYRO_CAL_MAX_VAR) {
        startGyroCal();            // العربية اتحركت: نعيد من الأول
      } else {
        gBiasZ = mean;
        gyroCalibrated = true;
        yaw = 0;
      }
    }
    return;
  }

  // بعد المعايرة: نشيل الـ bias ونجمع الـ yaw
  gz = (raw - gBiasZ) * YAW_SIGN * YAW_SCALE;
  float used = (fabsf(gz) < YAW_DEADBAND) ? 0 : gz;
  yaw += used * dt;
  if (yaw > 180)  yaw -= 360;
  if (yaw < -180) yaw += 360;
}

// ==================================================================
//  للملف الرئيسي
// ==================================================================
void initSensors() {
  for (int i = 0; i < 3; i++) {
    pinMode(sonars[i].trig, OUTPUT);
    digitalWrite(sonars[i].trig, LOW);
    pinMode(sonars[i].echo, INPUT);
    sonars[i].cm = -1;
    attachInterruptArg(digitalPinToInterrupt(sonars[i].echo), echoISR, &sonars[i], CHANGE);
  }

  mpuOk = mpuInit();
  startGyroCal();
  lastImuUs = micros();

  tof.setTimeout(100);
  tofOk = tof.init();
  if (tofOk) tof.startContinuous();
}

void updateSensors() {
  updateSonars();
  updateTof();
  updateImu();
}

float tofMeters() {
  if (tofMm < 0) return -1.0f;
  int correctedMm = tofMm - TOF_BIAS_MM;
  return correctedMm > 0 ? correctedMm / 1000.0f : 0.0f;
}
float cmToM(float cm) { return cm < 0 ? -1 : cm / 100.0f; }

// رد أمر d: سطر واحد بوحدات ROS
//   us1 us2 us3 tof   -> بالمتر (-1 = مفيش قراية)
//   yaw               -> بالراديان
//   gz                -> بالراديان في الثانية
void sendSensorLine() {
  float tofM = tofMeters();
  Serial.printf("%.3f %.3f %.3f %.3f %.4f %.4f\n",
                cmToM(sonars[0].cm), cmToM(sonars[1].cm), cmToM(sonars[2].cm),
                tofM, yaw * DEG_TO_RAD, gz * DEG_TO_RAD);
}
