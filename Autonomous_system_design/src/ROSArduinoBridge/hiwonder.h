/*
 * ============================================================
 *  hiwonder.h: الكلام مع درايفر الـ Hiwonder على الـ I2C
 * ============================================================
 *  الدرايفر فيه microcontroller خاص بيه، بيعدّ الـ encoders
 *  وبيشغّل PID السرعة بنفسه. إحنا بس بنكتب ونقرا أرقام.
 *  شكل البيانات متاخد من كود PX4 الرسمي للدرايفر ده.
 * ============================================================
 */
#pragma once
#include <Wire.h>

#define HW_ADDR            0x34    // عنوانه (ثابت)
#define HW_REG_BATTERY     0x00    // 2 bytes: فولت البطارية بالمللي فولت
#define HW_REG_MOTOR_TYPE  0x14    // 1 byte: نوع الموتور
#define HW_REG_POLARITY    0x15    // 1 byte: اتجاه العداد (0 أو 1)
#define HW_REG_FIXED_PWM   0x1F    // 4 bytes: PWM مباشر لكل مخرج (-100..100)
#define HW_REG_FIXED_SPEED 0x33    // 4 bytes: سرعة لكل مخرج (نبضات في 10ms)
#define HW_REG_ENC_TOTAL   0x3C    // 16 byte: 4 عدادات، كل واحد 4 bytes (little-endian)

#define HW_MOTOR_JGB37     3       // نوع الموتور: JGB37-520

bool hwFound = false;

// بتكتب byte واحد
bool hwWrite8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(HW_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// بتكتب 4 أرقام، رقم لكل مخرج من M1 لـ M4
bool hwWrite4(uint8_t reg, const int8_t v[4]) {
  Wire.beginTransmission(HW_ADDR);
  Wire.write(reg);
  for (int i = 0; i < 4; i++) Wire.write((uint8_t)v[i]);
  return Wire.endTransmission() == 0;
}

// بتقرا n bytes
bool hwRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(HW_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)HW_ADDR, (size_t)n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// فولت البطارية (-1 لو القراية فشلت)
float hwBattery() {
  uint8_t b[2];
  if (!hwRead(HW_REG_BATTERY, b, 2)) return -1;
  return (b[0] | (b[1] << 8)) / 1000.0f;
}

// بتجهّز الدرايفر: نوع الموتور واتجاه العداد
bool hwInit() {
  hwFound = (hwBattery() >= 0);
  if (!hwFound) return false;
  if (!hwWrite8(HW_REG_MOTOR_TYPE, HW_MOTOR_JGB37)) return hwFound = false;
  delay(5);
  if (!hwWrite8(HW_REG_POLARITY, HW_POLARITY)) return hwFound = false;
  delay(5);
  return true;
}
