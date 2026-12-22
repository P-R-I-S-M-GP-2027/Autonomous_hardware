/*
 * ============================================================
 *  encoder_driver.h: قراية العدادات من الـ Hiwonder
 * ============================================================
 *  نفس أسامي الدوال اللي في فيرموير صاحبتكم:
 *    readEncoder(LEFT) / readEncoder(RIGHT)
 *    resetEncoders()
 *
 *  الفرق: مفيش interrupts ولا PCNT. أسلاك الـ encoders متوصلة
 *  في الـ Hiwonder، وهو بيعدّ، وإحنا بنقرا الرقم بس.
 * ============================================================
 */
#pragma once
#include "hiwonder.h"

#define LEFT  0
#define RIGHT 1

int32_t encBase[4] = {0, 0, 0, 0};   // قيمة العداد وقت آخر تصفير
int32_t encLast[2] = {0, 0};          // آخر قراية ناجحة (لو قراية فشلت نرجعها)

// بيقرا الـ 4 عدادات الخام من الـ Hiwonder
bool readRawCounts(int32_t out[4]) {
  uint8_t b[16];
  if (!hwRead(HW_REG_ENC_TOTAL, b, 16)) return false;
  for (int i = 0; i < 4; i++) {
    out[i] = (int32_t)((uint32_t)b[i * 4] | ((uint32_t)b[i * 4 + 1] << 8) |
                       ((uint32_t)b[i * 4 + 2] << 16) | ((uint32_t)b[i * 4 + 3] << 24));
  }
  return true;
}

// بيقرا الشمال واليمين مع بعض في قراية واحدة (أسرع من مرتين)
void readEncoders(int32_t& left, int32_t& right) {
  int32_t raw[4];
  if (readRawCounts(raw)) {
    // الطرح بالـ uint32 بيتعامل صح لو العداد لفّ وعدّى أقصى رقم
    encLast[LEFT]  = (int32_t)((uint32_t)raw[LEFT_CH - 1]  - (uint32_t)encBase[LEFT_CH - 1])  * LEFT_DIR;
    encLast[RIGHT] = (int32_t)((uint32_t)raw[RIGHT_CH - 1] - (uint32_t)encBase[RIGHT_CH - 1]) * RIGHT_DIR;
  }
  left  = encLast[LEFT];
  right = encLast[RIGHT];
}

long readEncoder(int i) {
  int32_t l, r;
  readEncoders(l, r);
  return (i == LEFT) ? l : r;
}

// مفيش أمر تصفير في الـ Hiwonder، فبنحفظ القيمة الحالية ونطرحها بعد كده
void resetEncoders() {
  int32_t raw[4];
  if (readRawCounts(raw)) {
    for (int i = 0; i < 4; i++) encBase[i] = raw[i];
  }
  encLast[LEFT] = encLast[RIGHT] = 0;
}
