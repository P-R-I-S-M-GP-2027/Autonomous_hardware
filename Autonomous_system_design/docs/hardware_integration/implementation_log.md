# Direct Raspberry Pi hardware setup

Enable I²C and give the ROS user access to /dev/i2c-1 and the GPIO chip.
The physical launch expects the following devices on the Pi header.

| Device | Connection | ROS interface |
| --- | --- | --- |
| Hiwonder JGB37 controller | I²C 0x34, M1 left and M2 right | /cmd_vel (Twist), /joint_states, /odom |
| MPU6050 aligned with base_link | I²C 0x68 | /imu (Imu) |
| VL53L0X | I²C 0x29 | /tof/range (Range) |
| Three ultrasonic sensors | BCM trigger and echo pairs | /ultrasound/front_left, /ultrasound/front, /ultrasound/front_right (Range) |

Use BCM 2 and 3 for SDA and SCL. Use 3.3 V compatible signals and a common
ground. Level-shift 5 V echo signals before connecting to Pi inputs.
See the [GPIO Zero distance sensor wiring guide](https://gpiozero.readthedocs.io/en/stable/api_input.html#distancesensor).

Set trigger_echo_bcm in src/autonomous_bringup/config/sensors.yaml to six
distinct BCM numbers in left, center, right order, trigger first in each
pair. The default leaves sonar disabled. Check the inherited 80 mm ToF
correction and set gyro_z_bias to the stationary Z rate in rad/s.
The EKF uses yaw rate only from the IMU.

## Standalone drive

The launch file starts `autonomous_hardware/drive_node` directly. It accepts
`geometry_msgs/msg/Twist` on `/cmd_vel` (override with `cmd_vel_topic`).
The drive updates at 50 Hz and sends wheel speed targets to the Hiwonder
board. Its onboard PID uses ticks per 10 ms. Configure dimensions, encoder
signs, limits and the 0.3 s command timeout in
`src/autonomous_hardware/config/drive.yaml`. The drive requests a stop
and exits on an encoder or motor I/O failure. This shuts down the launch.

Wheel feedback supplies `/joint_states` to robot_state_publisher and
`/odom` to the EKF. The EKF combines wheel data with `/imu` and publishes
`/odometry/filtered` and the transform from odom to base_footprint.
Range topics are available for downstream nodes. Bringup alone does not
perform obstacle avoidance or generate velocity commands.

## Run on the Pi

Install the ROS workspace dependencies and a GPIO Zero pin factory such as
python3-lgpio. Install the Python drivers in the environment used by the
ROS scripts. For a virtual environment use the system Python with
--system-site-packages and build with that interpreter.

```bash
source /opt/ros/jazzy/setup.bash
python3 -m pip install -r src/autonomous_bringup/requirements.txt
python3 "$(command -v colcon)" build --symlink-install
source install/setup.bash
ros2 launch autonomous_bringup physical_robot.launch.py
```

Verify wheel direction and counts with wheels raised. The configuration
assumes 896 ticks per revolution and limits speed to 6 ticks per 10 ms.
The standalone drive uses a wheel radius of 0.03425 m and separation of 0.173 m.
The in-process watchdog requests zero speed after one second without writes.
It cannot stop motors after process or bus failure. Provide an independent
motor cutoff before powered testing.

## Check the stack without devices

Use a separate ROS domain from any running robot.

```bash
export ROS_DOMAIN_ID=84
ros2 launch autonomous_bringup physical_robot.launch.py mock_hardware:=true
```

This uses simulated wheel feedback, stationary IMU readings and fixed
one-metre ranges. The camera stays off by default. Check for messages on /joint_states, /odom and /odometry/filtered.

## Run all package tests

From the workspace root with ROS Jazzy sourced, run

```bash
colcon build --symlink-install
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

The bringup tests run `python3 tools/check_mock_stack.py`, which can also
run alone. It launches six nodes with mock hardware and checks ten streams,
sensor frames, wheel transforms, EKF connections, speed limiting, invalid
commands, forward motion, turning, reverse and timeout braking. The mock
IMU remains stationary, so the turn test checks wheel odometry.
Localhost ROS discovery must be available. The test selects a random
domain from 10 through 99 and remaps commands to a unique input topic.

Optional camera and RViz processes stay off. The mock test does not validate
physical wiring, motor direction, or sensor calibration.
