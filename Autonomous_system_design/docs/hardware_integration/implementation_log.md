# Direct Raspberry Pi hardware setup

Enable I²C and give the ROS user access to /dev/i2c-1 and the GPIO chip.
The physical launch expects the following devices on the Pi header.

| Device | Connection | ROS interface |
| --- | --- | --- |
| Hiwonder JGB37 controller | I²C 0x34, M1 left and M2 right | ros2_control wheel joints |
| MPU6050 aligned with base_link | I²C 0x68 | /imu (Imu) |
| VL53L0X | I²C 0x29 | /tof/range (Range) |
| Three ultrasonic sensors | BCM trigger and echo pairs | /ultrasound/front_left, /ultrasound/front, /ultrasound/front_right (Range) |

Use BCM 2 and 3 for SDA and SCL. Use 3.3 V compatible signals and a common
ground. Level-shift 5 V echo signals before connecting to Pi inputs.
See the [GPIO Zero distance sensor wiring guide](https://gpiozero.readthedocs.io/en/stable/api_input.html#distancesensor).

The trigger_echo_bcm setting in src/autonomous_bringup/config/sensors.yaml enables
sonar using BCM trigger/echo pairs 17/27 (left), 22/23 (center), and 24/25
(right). Set all six entries to -1 to disable sonar. Each sonar reading is corrected
by subtracting 80 mm and clamped to a minimum of 20 mm. The ToF sensor has its own
80 mm correction. The IMU subtracts 0.1 rad/s from the measured yaw rate.
The EKF uses yaw rate only from the IMU.
On forward commands, the physical velocity bridge steers toward a clear side at
850 mm or closer (0.08 m/s cap, 0.4 rad/s). It stops if both sides are blocked,
any sonar reads 140 mm or less, or a reading is invalid or missing for 0.6 s.
Reverse and in-place rotation pass through. This is reactive steering only.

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
The controller uses a wheel radius of 0.03425 m and separation of 0.173 m.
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
one-metre ranges. The camera stays off by default. Check for both
controllers reporting active and for messages on /odometry/filtered.

## Run all package tests

From the workspace root with ROS Jazzy sourced, run

```bash
colcon build --symlink-install
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

The bringup tests run `python3 tools/check_mock_stack.py`, which can also
run alone. It launches the default nine nodes including both controllers
with mock hardware. It checks controller activation, ten message streams,
forward motion in wheel and filtered odometry, and braking after commands
stop. Localhost ROS discovery must be available. The test selects a random
domain from 10 through 99. Run it on a host without active physical robot
nodes because the controller output topic is shared within a domain.

Optional camera and RViz processes stay off. The mock test does not validate
physical wiring, motor direction, or sensor calibration.

## Opt-in physical lane following

The camera connects to the laptop. Position it so it moves with the robot
and sees both tape markings. Use the same ROS domain on both computers, with
synchronized clocks and ROS discovery enabled across the LAN. Rebuild and
source the updated workspace on each machine. RViz stays off by default.

For a persistent camera session, run this on the laptop first.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup laptop_camera.launch.py
```

Then run this on the Pi. Keep the wheels raised for initial checks and
have a motor cutoff available. Use only one command source.

```bash
source install/pi/setup.bash  # use install/setup.bash for a regular colcon build
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup physical_robot.launch.py autonomous:=true
```

Alternatively, skip the persistent session and append
`laptop_host:=user@laptop` to the Pi command. This uses an existing verified
SSH key login and the laptop workspace at
`~/Autonomous_hardware/Autonomous_system_design/install/setup.bash`.
The Pi passes its domain ID to that session. Ending the SSH session shuts
down the robot launch. Do not start both laptop sessions at once.
Use `mock_hardware:=true` to test without powering the wheels.
Without autonomous mode, debug_camera:=true plus laptop_host starts only
the camera side of this feature, leaving driving under external control.

The laptop lane_vision subscriber decodes /camera/image_raw/compressed.
It publishes /lane/offset_px (geometry_msgs/Vector3Stamped) with the
original frame timestamp, horizontal offset in vector.x and NaN for a
missing lane. The Pi subscribes to this offset and reads its own sensors.
A frame older than 400 ms or more than 50 ms in the future is rejected.
The Pi does not need a video device or a JPEG subscription.

The laptop vision node looks for two
dark tape markings bracketing the center in a 640 by 480 normalized image.
It uses the lane_follower_node section of config.yaml for ROI, tape dimensions,
kp_px, max_angular, drive_speed (0.08 m/s), startup_delay and track_length_m.
It uses EKF position for a displacement limit from the starting point. It does
not implement the simulation's scripted lane changes or distance along a curve.
The velocity bridge steers around nearby objects using the nearest front sonar
or ToF reading and both side sonars. Its thresholds are in sensors.yaml.

The driver sends zero velocity if the lane is ambiguous, a range is at or below
140 mm, or any required input expires. Timeouts are 0.6 s for each sonar and
0.4 s for JPEG, ToF, IMU, wheel odometry and EKF odometry. Motion can resume
automatically after two continuous seconds of valid readings. A missing camera
or out-of-range ToF may therefore keep the robot stationary.

Run `python3 tools/check_lane_pipeline.py` after sourcing the built workspace
to verify the command, controller and odometry with mock hardware, synthetic
JPEGs and interrupted sensor streams. This test uses a separate local ROS domain.
