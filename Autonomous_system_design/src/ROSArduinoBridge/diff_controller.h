#pragma once
#include "encoder_driver.h"
#include "motor_driver.h"

struct SetPointInfo {
  double TargetTicksPerFrame;
  int32_t Encoder;
  int32_t PrevEnc;
  int PrevInput;
  int ITerm;
  long output;
};

SetPointInfo leftPID, rightPID;

int Kp = 20;
int Kd = 12;
int Ki = 0;
int Ko = 50;

bool moving = false;

inline void resetPID() {
  leftPID.TargetTicksPerFrame  = 0.0;
  leftPID.Encoder              = readEncoder(LEFT);
  leftPID.PrevEnc              = leftPID.Encoder;
  leftPID.output               = 0;
  leftPID.PrevInput            = 0;
  leftPID.ITerm                = 0;

  rightPID.TargetTicksPerFrame = 0.0;
  rightPID.Encoder             = readEncoder(RIGHT);
  rightPID.PrevEnc             = rightPID.Encoder;
  rightPID.output              = 0;
  rightPID.PrevInput           = 0;
  rightPID.ITerm               = 0;
}

inline void doPID(SetPointInfo *p) {
  int input = p->Encoder - p->PrevEnc;
  long Perror = (long)p->TargetTicksPerFrame - input;

  long output = (Kp * Perror - Kd * (input - p->PrevInput) + p->ITerm) / Ko;
  p->PrevEnc = p->Encoder;

  output += p->output;
  if (output >= 255) {
    output = 255;
  } else if (output <= -255) {
    output = -255;
  } else {
    p->ITerm += Ki * Perror;
  }

  p->output = output;
  p->PrevInput = input;
}

inline void updatePID() {
  leftPID.Encoder  = readEncoder(LEFT);
  rightPID.Encoder = readEncoder(RIGHT);

  if (!moving) {
    if (leftPID.PrevInput != 0 || rightPID.PrevInput != 0) resetPID();
    return;
  }

  doPID(&leftPID);
  doPID(&rightPID);
  setMotorSpeeds((int)leftPID.output, (int)rightPID.output);
}
