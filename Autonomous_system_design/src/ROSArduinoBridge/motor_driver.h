#pragma once
#include <Arduino.h>
#include "commands.h"

// ZK-5AD Pins (M1 = Right, M2 = Left)
#define M1_R_D0 15
#define M1_R_D1 16
#define M2_L_D2 18
#define M2_L_D3 17

inline void initMotorController() {
  pinMode(M1_R_D0, OUTPUT);
  pinMode(M1_R_D1, OUTPUT);
  pinMode(M2_L_D2, OUTPUT);
  pinMode(M2_L_D3, OUTPUT);
  analogWrite(M1_R_D0, 0);
  analogWrite(M1_R_D1, 0);
  analogWrite(M2_L_D2, 0);
  analogWrite(M2_L_D3, 0);
}

inline void setMotorSpeed(int i, int spd) {
  spd = constrain(spd, -255, 255);
  int pinA = (i == LEFT) ? M2_L_D2 : M1_R_D0;
  int pinB = (i == LEFT) ? M2_L_D3 : M1_R_D1;

  if (spd > 0) {
    analogWrite(pinA, spd);
    analogWrite(pinB, 0);
  } else if (spd < 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, -spd);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
  }
}

inline void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  setMotorSpeed(LEFT, leftSpeed);
  setMotorSpeed(RIGHT, rightSpeed);
}
