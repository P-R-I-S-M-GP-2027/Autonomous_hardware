/*
 * ============================================================
 *  motor_driver.h: تحريك الموتورات عن طريق الـ Hiwonder
 * ============================================================
 *  نفس أسامي الدوال اللي في فيرموير صاحبتكم:
 *    initMotorController()
 *    setMotorSpeeds(left, right)     <- سرعة بالـ PID (أمر m)
 *    setMotorPwm(left, right)        <- PWM مباشر (أمر o)
 *
 *  الفرق: مفيش PWM على بنات الـ ESP32 خالص.
 *  إحنا بنبعت السرعة للـ Hiwonder، وهو اللي بيشغّل الـ PID.
 * ============================================================
 */
#pragma once
#include "hiwonder.h"

// ------------------------------------------------------------
// تحويل الوحدة:
//   الـ Pi بيبعت: ticks في 1/60 ثانية (16.7ms)
//   الـ Hiwonder بيفهم: نبضات في 10ms
//   يعني: نضرب في 10 / 16.7 = 60 / 100 = 0.6
//   مثال: الـ Pi يبعت 20 -> الـ Hiwonder ياخد 12
// ------------------------------------------------------------
const float PI_TO_HW = PI_RATE_HZ / 100.0f;

void initMotorController() {
  hwInit();
}

// بيحط رقم الشمال واليمين في مكانهم الصح من الـ 4 مخارج
void fillChannels(int8_t out[4], int left, int right) {
  for (int i = 0; i < 4; i++) out[i] = 0;
  out[LEFT_CH - 1]  = (int8_t)left;
  out[RIGHT_CH - 1] = (int8_t)right;
}

// سرعة بالـ PID اللي جوه الـ Hiwonder
// left و right بوحدة الـ Pi (ticks في 1/60 ثانية)
bool setMotorSpeeds(long left, long right) {
  long l = lroundf(left  * PI_TO_HW) * LEFT_DIR;
  long r = lroundf(right * PI_TO_HW) * RIGHT_DIR;
  l = constrain(l, -127, 127);
  r = constrain(r, -127, 127);
  int8_t v[4];
  fillChannels(v, (int)l, (int)r);
  return hwWrite4(HW_REG_FIXED_SPEED, v);
}

// PWM مباشر من غير PID: الـ Pi بيبعت -255..255 والـ Hiwonder بيفهم -100..100
bool setMotorPwm(long left, long right) {
  long l = constrain(left,  -255L, 255L) * 100 / 255 * LEFT_DIR;
  long r = constrain(right, -255L, 255L) * 100 / 255 * RIGHT_DIR;
  int8_t v[4];
  fillChannels(v, (int)l, (int)r);
  return hwWrite4(HW_REG_FIXED_PWM, v);
}

// وقوف: بنصفّر الاتنين عشان أي وضع كان شغال يقف
bool stopMotors() {
  int8_t zero[4] = {0, 0, 0, 0};
  bool speedOk = hwWrite4(HW_REG_FIXED_SPEED, zero);
  bool pwmOk = hwWrite4(HW_REG_FIXED_PWM, zero);
  return speedOk && pwmOk;
}
