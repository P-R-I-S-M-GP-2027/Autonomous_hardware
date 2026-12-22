/*
 * ============================================================
 *  commands.h: قاموس الأوامر اللي الـ Pi بيبعتها
 * ============================================================
 *  كل أمر حرف واحد، وبعده أرقام مفصولة بمسافة، وبينتهي بـ \r
 *  وكل أمر بيرد بسطر واحد بالظبط
 *
 *  الأوامر اللي edges_base بيستخدمها (زي فيرموير صاحبتكم بالظبط):
 *    b          -> السرعة                          "115200"
 *    e          -> عداد الشمال واليمين             "4930 5012"
 *    m L R      -> سرعة بالـ ticks في 1/60 ثانية    "OK"
 *    r          -> تصفير العدادات                  "OK"
 *    o L R      -> PWM مباشر من -255 لـ 255         "OK"
 *
 *  أوامر جديدة:
 *    d          -> الحساسات: us1 us2 us3 tof (متر) yaw (rad) gz (rad/s)
 *    z          -> تصفير الـ yaw                    "OK"
 *    c          -> إعادة معايرة الـ gyro            "OK" (العربية لازم تبقى واقفة)
 *    v          -> فولت البطارية                    "11.82"
 *    s          -> حالة كل حاجة في سطر (للاختبار بس)
 * ============================================================
 */
#pragma once

#define GET_BAUDRATE    'b'
#define READ_ENCODERS   'e'
#define MOTOR_SPEEDS    'm'
#define RESET_ENCODERS  'r'
#define MOTOR_RAW_PWM   'o'
#define STOP_MOTORS     'x'  // Stop M1-M4 in both speed and PWM modes

#define READ_SENSORS    'd'
#define READ_TOF        't'  // tof: latest distance in meters
#define READ_ULTRASONIC 'u'  // us1, us2, us3: latest distance in meters
#define READ_YAW        'y'  // yaw: relative angle in degrees
#define ZERO_YAW        'z'
#define CALIBRATE_GYRO  'c'
#define READ_BATTERY    'v'
#define STATUS          's'

#define RAW_ENCODERS 'a'  // Raw counts in M1 M2 M3 M4 order
