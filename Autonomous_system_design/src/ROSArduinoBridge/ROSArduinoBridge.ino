/*
 * ============================================================
 *  ROSArduinoBridge: الفيرموير النهائي على الـ ESP32-S3
 * ============================================================
 *  الـ ESP32 هنا "مترجم" بين الـ Raspberry Pi والعربية:
 *
 *    Raspberry Pi  <-- USB سيريال -->  ESP32  <-- I2C -->  Hiwonder (موتورات + encoders)
 *                                              <-- I2C -->  MPU6050 + VL53L0X
 *                                              <-- بنات -->  3 ultrasonic
 *
 *  نفس فكرة فيرموير صاحبتكم (ROSArduinoBridge) بالظبط:
 *  الـ Pi بيبعت أمر من حرف واحد، والـ ESP32 بينفّذ ويرد بسطر واحد.
 *
 *  الملفات:
 *    config.h          <- كل البنات والإعدادات (الوحيد اللي هتعدّل فيه)
 *    commands.h        <- حروف الأوامر
 *    hiwonder.h        <- الكلام مع الـ Hiwonder على الـ I2C
 *    motor_driver.h    <- تحريك الموتورات
 *    encoder_driver.h  <- قراية العدادات
 *    sensors.h         <- الحساسات
 *
 *  المكتبة المطلوبة: VL53L0X بتاعة Pololu
 *
 *  ⚠️ الفيرموير ده مبيطبعش أي حاجة غير ردود الأوامر.
 *     أي طباعة زيادة هتبوّظ قراية edges_base على الـ Pi.
 * ============================================================
 */

#include "config.h"
#include "commands.h"
#include "hiwonder.h"
#include "motor_driver.h"
#include "encoder_driver.h"
#include "sensors.h"

// ================== متغيرات ==================
char     lineBuf[48];
int      lineLen = 0;
uint32_t lastMotorCmdMs = 0;
bool     moving = false;
bool     busReady = false;

// ================== تنفيذ الأمر ==================
// line = الأمر كامل، زي "m 20 22"
void runCommand(char* line) {
  char cmd = line[0];
  long arg1 = 0, arg2 = 0;
  // الأرقام اللي بعد الحرف (لو موجودة)
  int args = sscanf(line + 1, "%ld %ld", &arg1, &arg2);

  if (!busReady && cmd != GET_BAUDRATE) {
    Serial.println("ERR I2C_INIT");
    return;
  }

  switch (cmd) {

    case GET_BAUDRATE:              // b -> الـ Pi بيتأكد إن ده الفيرموير الصح
      Serial.println(BAUDRATE);
      break;

    case READ_ENCODERS: {           // e -> عداد الشمال واليمين
      int32_t l, r;
      readEncoders(l, r);
      Serial.printf("%ld %ld\n", (long)l, (long)r);
      break;
    }

    case RESET_ENCODERS:            // r -> تصفير
      resetEncoders();
      Serial.println("OK");
      break;

    case RAW_ENCODERS: {
      int32_t counts[4];
      if (!readRawCounts(counts)) Serial.println("ERR ENCODER_I2C");
      else Serial.printf("%ld %ld %ld %ld\n", (long)counts[0], (long)counts[1],
                         (long)counts[2], (long)counts[3]);
      break;
    }

    case STOP_MOTORS:
    case MOTOR_SPEEDS:
    case MOTOR_RAW_PWM: {
      if (cmd != STOP_MOTORS && args != 2) {
        Serial.println("ERR ARGS");
        break;
      }
      bool drive = cmd != STOP_MOTORS && (arg1 != 0 || arg2 != 0);
      if (drive && !hwFound) {
        Serial.println("ERR HIWONDER");
        break;
      }
      bool ok = !drive ? stopMotors() :
                cmd == MOTOR_SPEEDS ? setMotorSpeeds(arg1, arg2) :
                                      setMotorPwm(arg1, arg2);
      if (!ok) {
        hwFound = false;
        moving = !stopMotors();
        Serial.println(moving ? "ERR STOP_I2C" : "ERR MOTOR_I2C");
        break;
      }
      lastMotorCmdMs = millis();
      moving = drive;
      Serial.println("OK");
      break;
    }

    case READ_TOF:
      if (strcmp(line, "tof") == 0)
        Serial.printf("ToF: %.3f m\n", tofMeters());
      else
        Serial.println("ERR use tof");
      break;

    case READ_ULTRASONIC: {
      if (line[1] != 's' || line[2] < '1' || line[2] > '3' || line[3] != 0) {
        Serial.println("ERR use us1, us2 or us3");
        break;
      }
      int index = line[2] - '1';
      Serial.printf("US%d: %.3f m\n", index + 1, cmToM(sonars[index].cm));
      break;
    }

    case READ_SENSORS:              // d -> الحساسات
      sendSensorLine();
      break;

    case READ_YAW:
      if (strcmp(line, "yaw") != 0)
        Serial.println("ERR use yaw");
      else if (!mpuOk)
        Serial.println("ERR MPU6050");
      else if (!gyroCalibrated)
        Serial.println("Calibrating: keep still");
      else
        Serial.printf("Yaw: %.2f deg\n", yaw);
      break;

    case ZERO_YAW:                  // z
      zeroYaw();
      Serial.println("OK");
      break;

    case CALIBRATE_GYRO:            // c -> المعايرة بتتعمل في الخلفية 3 ثواني
      startGyroCal();
      Serial.println("OK");
      break;

    case READ_BATTERY:              // v
      Serial.printf("%.2f\n", hwBattery());
      break;

    case STATUS:                    // s -> للاختبار من الـ Serial Monitor
      Serial.printf("hiwonder=%s battery=%.2f mpu=%s gyro_cal=%s tof=%s moving=%d\n",
                    hwFound ? "OK" : "NO", hwBattery(),
                    mpuOk ? "OK" : "NO", gyroCalibrated ? "done" : "running",
                    tofOk ? "OK" : "NO", moving ? 1 : 0);
      break;

    default:
      Serial.println("Invalid Command");
      break;
  }
}

// ================== قراية السيريال ==================
// الـ Pi بيبعت \r في آخر كل أمر. والـ Serial Monitor بيبعت \n.
// الاتنين بيتقبلوا، والسطر الفاضي بيتجاهل.
void handleSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      lineBuf[lineLen] = 0;
      if (lineLen > 0) runCommand(lineBuf);
      lineLen = 0;
    } else if (lineLen < (int)sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    }
  }
}

// ================== Setup ==================
void setup() {
  Serial.begin(BAUDRATE);

  // Keep the serial diagnostic commands available even if the bus cannot start.
  if (!Wire.begin(I2C_SDA, I2C_SCL, I2C_CLOCK)) {
    while (true) {
      handleSerial();
      delay(1);
    }
  }
  Wire.setTimeOut(10);  // Bound individual I2C waits when a peripheral stalls.

  busReady = true;
  initMotorController();       // نوع الموتور واتجاه العداد
  moving = !stopMotors();
  if (moving) hwFound = false;
  resetEncoders();

  initSensors();               // الـ gyro بيبدأ يعاير في الخلفية: العربية لازم تبقى واقفة
}

// ================== Loop ==================
void loop() {
  handleSerial();
  updateSensors();

  // أمان: لو الـ Pi سكت، نوقف
  if (moving && millis() - lastMotorCmdMs > AUTO_STOP_MS) {
    moving = !stopMotors();
    if (moving) hwFound = false;
  }

  // لو الـ Hiwonder مكانش موجود وقت التشغيل، نحاول تاني كل ثانية
  static uint32_t lastRetryMs = 0;
  if (!hwFound && millis() - lastRetryMs > 1000) {
    lastRetryMs = millis();
    if (stopMotors()) {
      moving = false;
      if (hwInit()) hwFound = stopMotors();
    }
  }
}
