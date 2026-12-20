#pragma once
#include <Arduino.h>
#include "commands.h"

// Encoders (M1 = Right: GPIO 1/2, M2 = Left: GPIO 8/9)
#define ENC_R_A 1
#define ENC_R_B 2
#define ENC_L_A 8
#define ENC_L_B 9

volatile int32_t left_enc_pos  = 0;
volatile int32_t right_enc_pos = 0;

void IRAM_ATTR isrEncLeft() {
  if (digitalRead(ENC_L_B)) left_enc_pos--;
  else                      left_enc_pos++;
}

void IRAM_ATTR isrEncRight() {
  if (digitalRead(ENC_R_B)) right_enc_pos--;
  else                      right_enc_pos++;
}

inline void initEncoders() {
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncRight, RISING);
}

inline int32_t readEncoder(int i) {
  noInterrupts();
  int32_t val = (i == LEFT) ? left_enc_pos : right_enc_pos;
  interrupts();
  return val;
}

inline void resetEncoders() {
  noInterrupts();
  left_enc_pos  = 0;
  right_enc_pos = 0;
  interrupts();
}
