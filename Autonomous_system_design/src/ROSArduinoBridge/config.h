/*
 * ============================================================
 *  config.h: كل الإعدادات في مكان واحد
 *  ده الملف الوحيد اللي محتاج تعدّل فيه
 * ============================================================
 */
#pragma once

// ================== الكلام مع الـ Raspberry Pi ==================
// لازم يبقى نفس الرقم اللي في edges_base على الـ Pi
#define BAUDRATE          115200

// لو الـ Pi مبعتش أمر حركة (m أو o) في الوقت ده، الموتورات تقف لوحدها
#define AUTO_STOP_MS      1000

// لازم يبقى نفس pid_rate_hz في edges_control.xacro على الـ Pi.
// الـ Pi بيبعت السرعة بوحدة "ticks في 1/60 ثانية"
#define PI_RATE_HZ        60

// ================== الـ I2C ==================
// الـ Hiwonder والـ MPU6050 والـ VL53L0X كلهم على نفس السلكين
#define I2C_SDA           12
#define I2C_SCL           13
#define I2C_CLOCK         100000   // لو الأسلاك قصيرة ممكن 400000

// ================== درايفر الـ Hiwonder ==================
// المخرج اللي متوصل بكل عجلة: 1 = M1 ... 4 = M4
// (بتعرفها من كود 01_hiwonder_test بأمر c)
#define LEFT_CH           1
#define RIGHT_CH          2

// لو العجلة بتلف لورا وهي المفروض قدام، خليها -1
// الإشارة دي بتتطبق على السرعة وعلى العداد مع بعض
#define LEFT_DIR          1
#define RIGHT_DIR         1

// اتجاه عدّ الـ encoder جوه الـ Hiwonder (0 أو 1)
// لازم: لما المخرج ياخد PWM موجب، العداد بتاعه يزيد.
// لو غلط، الـ PID اللي جوه الـ Hiwonder هيجري لآخر سرعة أو مش هيتحرك
#define HW_POLARITY       0

// عدد النبضات في لفة العجلة (بتتأكد منه في كود 01_hiwonder_test)
// الرقم ده لازم يبقى نفس enc_ticks_per_rev على الـ Pi
#define TICKS_PER_REV     2464

// ================== الـ Ultrasonic ==================
// الترتيب ده هو ترتيب الأرقام اللي بترجع في أمر d
#define TRIG_1            4
#define ECHO_1            5
#define TRIG_2            6
#define ECHO_2            7
#define TRIG_3            10
#define ECHO_3            11

#define SONAR_TIMEOUT_US  30000    // أقصى وقت نستنى فيه الصدى (حوالي 5 متر)
#define SONAR_GAP_US      10000    // راحة بين حساس والتاني عشان الصدى ميتلخبطش
#define SONAR_MIN_CM      2.0f
#define SONAR_MAX_CM      400.0f
// VL53L0X measured distance minus actual distance, in millimeters.
#define TOF_BIAS_MM       80

// ================== الـ IMU ==================
#define IMU_HZ            100
#define GYRO_CAL_SAMPLES  300      // 3 ثواني معايرة أول ما يشتغل
#define GYRO_CAL_MAX_VAR  0.2f     // لو الـ gyro اتهز أكتر من كده، يعيد المعايرة
// Three measured 90-degree turns: 88.82 + 87.44 + 89.04 degrees.
#define YAW_SCALE (270.0f / 265.30f)
#define YAW_DEADBAND      0.10f    // deg/s: أقل من كده نعتبره صفر عشان الـ yaw ميزحفش

// عكس اتجاه الـ yaw لو طلع بالعكس.
// المطلوب في ROS: العربية تلف عكس عقارب الساعة = yaw يزيد
#define YAW_SIGN          1
