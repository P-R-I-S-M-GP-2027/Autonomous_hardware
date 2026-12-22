# ESP32-S3 Hiwonder bridge for ROS 2 Jazzy

Use a USB data cable. Upload selects UART for the known QinHeng adapter 5C93043141 and native USB CDC otherwise. Use ESP_INTERFACE=uart ./esp build for a UART build or ESP_INTERFACE=usb to force native USB.
The ZIP targets a different motor driver. Use the sketch in this directory.
Arduino CLI needs esp32:esp32 and Pololu VL53L0X. The host needs Jazzy,
rclpy, geometry_msgs, sensor_msgs, std_msgs and python3-serial.

Run from this folder. Replace /dev/ttyACM0 with the ESP port shown by
`arduino-cli board list`. Close Serial Monitor and any edges_base process first.

```bash
./esp test
./esp upload /dev/ttyACM0
./esp run -p port:=/dev/ttyACM0
```

Upload builds and flashes the sketch. Skip upload if this firmware is already
installed. Keep the robot still for gyro calibration at startup. The node
checks b, s and d at 115200 baud. In a second terminal run

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /encoder_ticks
```

At 25 Hz, /encoder_ticks gives left and right counts, /joint_states gives
wheel angles in radians, /us1 through /us3 and /tof give metres (-1 invalid),
/yaw gives radians and /gyro_z gives rad/s. Sensor topics use Float32.
Check the MPU and gyro status before relying on yaw. Missing IMU data can
look like zero. This standalone bridge does not publish odometry or TF.

## Wiring and motion

I2C SDA 12, SCL 13 at 100 kHz for Hiwonder, MPU6050 and VL53L0X.
Left M1, right M2. Ultrasonic trigger/echo pairs 4/5, 6/7, 10/11.
Use 3.3 V logic on ESP inputs. Check config.h for directions and calibration.

With wheels raised, turn each wheel forward one revolution by hand and
verify its count increases by 896. Confirm radius and wheel centre spacing
against the robot. Stop the read-only node with Ctrl+C before enabling drive.

```bash
./esp run -p port:=/dev/ttyACM0 -p enable_drive:=true \
  -p wheel_radius:=0.03425 -p wheel_separation:=0.173 -p ticks_per_rev:=896
```

Use /cmd_vel (geometry_msgs/msg/Twist) at 10 Hz or faster. Forward is
linear.x in m/s and turning is angular.z in rad/s. Commands expire after
0.3 s. Firmware watchdog is 1 s. The initial max_ticks limit is 10 ticks
per 1/60 s. Check both wheel directions at low speed before ground testing.
