#include "commands.h"
#include "motor_driver.h"
#include "encoder_driver.h"
#include "diff_controller.h"
#include "sensors.h"

#define BAUDRATE            115200
#define PID_INTERVAL_MS     20     // 50 Hz (matches DiffDriveHardware)
#define SENSOR_INTERVAL_MS  40     // Staggered ultrasonic + ToF
#define AUTO_STOP_INTERVAL  2000   // Safety watchdog (ms)

unsigned long nextPID    = 0;
unsigned long nextSensor = 0;
unsigned long lastCmdMs  = 0;

String rxLine = "";

void runCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  char cmd = line.charAt(0);
  String args = (line.length() > 1) ? line.substring(1) : "";
  args.trim();

  switch (cmd) {
    case GET_BAUDRATE:
      Serial.println(BAUDRATE);
      break;

    case READ_ENCODERS:
      Serial.print(readEncoder(LEFT));
      Serial.print(" ");
      Serial.println(readEncoder(RIGHT));
      break;

    case RESET_ENCODERS:
      resetEncoders();
      resetPID();
      Serial.println("OK");
      break;

    case MOTOR_SPEEDS: {
      lastCmdMs = millis();
      int sp = args.indexOf(' ');
      if (sp > 0) {
        int leftTarget  = args.substring(0, sp).toInt();
        int rightTarget = args.substring(sp + 1).toInt();
        if (leftTarget == 0 && rightTarget == 0) {
          setMotorSpeeds(0, 0);
          resetPID();
          moving = false;
        } else {
          moving = true;
          leftPID.TargetTicksPerFrame  = leftTarget;
          rightPID.TargetTicksPerFrame = rightTarget;
        }
      }
      Serial.println("OK");
      break;
    }

    case UPDATE_PID: {
      int p1 = args.indexOf(':');
      int p2 = args.indexOf(':', p1 + 1);
      int p3 = args.indexOf(':', p2 + 1);
      if (p1 > 0 && p2 > p1 && p3 > p2) {
        Kp = args.substring(0, p1).toInt();
        Kd = args.substring(p1 + 1, p2).toInt();
        Ki = args.substring(p2 + 1, p3).toInt();
        Ko = args.substring(p3 + 1).toInt();
      }
      Serial.println("OK");
      break;
    }

    case READ_SENSORS:
      Serial.printf("%.4f %.4f %.3f %.3f %.3f %.3f\n",
                    yaw_rad, gz_rads, tof_m, us_m[0], us_m[1], us_m[2]);
      break;

    default:
      Serial.println("Invalid Command");
      break;
  }
}

void setup() {
  Serial.begin(BAUDRATE);
  initMotorController();
  initEncoders();
  resetPID();
  initSensors();

  unsigned long now = millis();
  nextPID    = now + PID_INTERVAL_MS;
  nextSensor = now + SENSOR_INTERVAL_MS;
  lastCmdMs  = now;
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (rxLine.length() > 0) {
        runCommand(rxLine);
        rxLine = "";
      }
    } else if (rxLine.length() < 64) {
      rxLine += c;
    }
  }

  unsigned long now = millis();
  updateIMU();

  if (now >= nextPID) {
    updatePID();
    nextPID = now + PID_INTERVAL_MS;
  }

  if (now >= nextSensor) {
    updateRangeSensors();
    nextSensor = now + SENSOR_INTERVAL_MS;
  }

  if (moving && (now - lastCmdMs > AUTO_STOP_INTERVAL)) {
    setMotorSpeeds(0, 0);
    resetPID();
    moving = false;
  }
}
