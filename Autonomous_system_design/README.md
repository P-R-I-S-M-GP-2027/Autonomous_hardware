# Autonomous Shell Car: Raspberry Pi 4 hardware

Sensors, camera, motor control and odometry for a small differential-drive car that follows a
lane marked with black tape and avoids obstacles. Lane detection and driving decisions run on
the laptop from the `Autonomous_system` repository.

## Stack identification

### Computers

| Machine | Role | Repository and workspace |
|---|---|---|
| Raspberry Pi 4 | Sensors, camera, motor control, odometry filter | `Autonomous_hardware`, `Autonomous_system_design` |
| Laptop | Lane detection, obstacle fusion, driving decisions, dashboard, simulation | `Autonomous_system`, `Autonomous_System_Working` |

Both use the branch `real-robot-integration` and the same `ROS_DOMAIN_ID` (42 in the examples).

### Hardware

| Part | Model | Connection | Settings |
|---|---|---|---|
| Motor driver | Hiwonder encoder motor driver | I2C `/dev/i2c-1`, address `0x34` | Motor type 3 (JGB37), left on M1, right on M2 |
| Motors | JGB37 geared motors with encoders | M1 and M2 | 896 ticks per wheel turn, gearbox included |
| IMU | MPU6050 | I2C `0x68` | Yaw-rate bias 0.0716 rad/s (4.1 deg/s) |
| Front distance | VL53L0X time of flight | I2C `0x29` | Bias 80 mm, range 0.05 to 2.0 m |
| Ultrasonic, 3 | Trigger and echo type | BCM trigger/echo: left 17/27, center 22/23, right 24/25 | Bias 0.01 m, range 0.05 to 4.0 m |
| Camera | OV5647 ribbon camera | CSI port | 640x480 at 15 fps, sent as JPEG |

I2C uses BCM 2 (SDA) and BCM 3 (SCL). Pi pins accept 3.3 V only, so level-shift 5 V echo
and I2C signals. Each bias is subtracted from the raw reading.

### Robot geometry

| Item | Value |
|---|---|
| Wheel radius | 0.03425 m |
| Wheel separation | 0.173 m |
| Travel per encoder tick | 0.24 mm |
| Motor limit | 46 ticks per 10 ms, 1.10 m/s per wheel |
| Side ultrasonic angle | 30 degrees outward |

### Software

| Layer | Used |
|---|---|
| Operating system | Ubuntu 24.04 |
| Middleware | ROS 2 Jazzy, Python 3.12, C++ for the motor driver |
| Motor control | `ros2_control`, `diff_drive_controller`, `autonomous_hardware/DiffDriveHardware` |
| Odometry | `robot_localization` EKF combining wheel odometry and IMU yaw rate |
| Vision | OpenCV, `cv_bridge`, `image_transport` with JPEG compression |
| Sensor drivers | Adafruit CircuitPython MPU6050 and VL53L0X, GPIO Zero |
| Simulation | Gazebo Sim with `ros_gz_bridge` |
| Tools | RViz, Tkinter dashboard |

### Data flow

```text
RASPBERRY PI 4                                          LAPTOP
CSI camera -> camera_ros --- /camera/image_raw/compressed --> camera_decoder
                                                              | /camera/image_decoded
                                                              v
                                                       camera_perception --+
3x ultrasonic + ToF ---- /ultrasound/*, /tof/scan --------> range_fusion --+-> motion_controller
Wheel odometry + IMU -> EKF -- /odometry/filtered --------> localization --+          |
                                                                                      |
Motors <- Hiwonder <- diff_controller <- twist_to_stamped <-------- /cmd_vel ---------+
```

### Nodes

| Node | Runs on | Publishes |
|---|---|---|
| `camera` (`camera_ros`), or `v4l2_camera` for USB | Pi | `/camera/image_raw/compressed` |
| `mpu6050` | Pi | `/imu` (100 Hz) |
| `vl53l0x` | Pi | `/tof/scan` (10 Hz) |
| `ultrasonic` | Pi | `/ultrasound/front_left`, `/ultrasound/front`, `/ultrasound/front_right` (5 Hz) |
| `controller_manager`, `joint_state_broadcaster`, `diff_controller` | Pi | `/joint_states`, `/odom` (50 Hz) |
| `ekf_filter_node` | Pi | `/odometry/filtered`, `odom` to `base_footprint` transform (50 Hz) |
| `twist_to_stamped` | Pi | `/diff_controller/cmd_vel` from `/cmd_vel` |
| `robot_state_publisher` | Pi | `/robot_description`, robot transforms |
| `camera_decoder` | Laptop | `/camera/image_decoded` |
| `camera_perception_node` | Laptop | `/lane/detected`, `/lane/error_px`, `/vision/obstacle_detected`, `/camera/lane_debug` |
| `range_fusion_node` | Laptop | `/obstacle/fused_dist`, `/obstacle/left_blocked`, `/obstacle/right_blocked` (20 Hz) |
| `localization_node` | Laptop | `/pose_rel`, `/imu_ok` |
| `motion_controller_node` | Laptop | `/cmd_vel`, `/lane_follower/state` (30 Hz) |
| `lane_follower_node` | Laptop | Older algorithm for comparison, publishes only under `/legacy` |

### Message types

| Topic | Type |
|---|---|
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` |
| `/camera/image_decoded`, `/camera/lane_debug` | `sensor_msgs/Image` |
| `/ultrasound/*`, `/tof/scan` | `sensor_msgs/LaserScan` (one beam on the real robot, `inf` when nothing is in range) |
| `/imu` | `sensor_msgs/Imu` (no orientation from the MPU6050) |
| `/odom`, `/odometry/filtered` | `nav_msgs/Odometry` |
| `/cmd_vel` | `geometry_msgs/Twist` |
| `/diff_controller/cmd_vel` | `geometry_msgs/TwistStamped` |
| `/pose_rel` | `geometry_msgs/Pose2D` |
| `/lane/error_px`, `/obstacle/fused_dist` | `std_msgs/Float32` |
| `/lane/detected`, `/vision/obstacle_detected`, `/obstacle/*_blocked` | `std_msgs/Bool` |

### Safety stops

- Navigation stops after 0.5 s without odometry, and shortly after losing the camera or lane.
- Navigation stops when an obstacle is within 0.14 m.
- `diff_controller` stops after 0.3 s without a command.
- The motor driver code sends a stop after 1 s without a command.
- Software cannot stop the motors after a Pi or I2C failure. Keep a physical power cutoff.

### Status

Builds, tests, topic connections and both Gazebo tasks have been checked in software. The
Pi side has been checked only with mock hardware. Wheel direction, encoder signs, sensor
biases and lane detection still need checking on the robot. The ribbon (CSI)
camera is the default. For a USB webcam add `camera_type:=usb` to the launch command.

## Packages in this workspace

| Package | Contents |
|---|---|
| `autonomous_hardware` | C++ `ros2_control` driver for the Hiwonder board, controller settings |
| `autonomous_bringup` | Sensor nodes, launch files, EKF and sensor settings |
| `autonomous_nav` | `twist_to_stamped` command converter |
| `autonomous_description` | Robot model |

## Install and build

Enable I2C, and give the user access to `/dev/i2c-1`, GPIO and video devices.

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-robot-state-publisher \
  ros-jazzy-robot-localization ros-jazzy-xacro ros-jazzy-v4l2-camera \
  ros-jazzy-camera-ros \
  ros-jazzy-compressed-image-transport v4l-utils i2c-tools python3-lgpio
cd Autonomous_system_design
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-clean-cache
source install/setup.bash
```

The sensor nodes also need the Python packages in
`src/autonomous_bringup/requirements.txt`. See the
[hardware notes](docs/hardware_integration/implementation_log.md) for the install steps.

The ribbon camera needs its own build of libcamera, because the ROS package of
version 0.8.0 crashes when the camera starts. Run this once on the Raspberry Pi. The
camera launch file finds the result in `~/libcamera`.

```bash
tools/build_libcamera.sh
```

## Run

```bash
# Raspberry Pi, from Autonomous_hardware/Autonomous_system_design
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup physical_robot.launch.py debug_camera:=true
```

```bash
# Laptop, from Autonomous_System_Working. The robot starts driving.
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup navigation.launch.py real_robot:=true task:=2
```

## Drive with the keyboard

Install once on the laptop: `sudo apt install ros-jazzy-teleop-twist-keyboard`.
Start the Pi launch first and leave `navigation.launch.py` off, because both publish
`/cmd_vel`. Lift the wheels on the first run.

```bash
export ROS_DOMAIN_ID=42
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.28
```

Hold a key to keep moving: `i` forward, `,` backward, `u`/`o` forward left/right,
`j`/`l` turn on the spot, `k` stop. `w`/`x` change the forward speed and `e`/`c` the turning
speed. Teleop does not stop for obstacles.

### Motor speed limit

`max_ticks_per_frame` in `src/autonomous_description/urdf/shellcar_control.xacro` caps each wheel. It
is 46 (1.10 m/s), which allows 1 m/s with a little room to steer. The model's wheel limit is
35 rad/s. The original cap was 6 (0.144 m/s).
**The new cap has not been tested on the real motors, which may top out lower.** To measure
them, lift the wheels, run teleop with `speed:=1.0`, hold `i` and read:

```bash
ros2 topic echo /joint_states --field velocity
```

Multiply the slower wheel's steady value (rad/s) by 0.03425 to get its top speed in m/s. Keep
`speed + 0.0865 * turn` below that, or the robot cannot steer. After changing the cap, rebuild
on the Pi and restart `physical_robot.launch.py`.

## Calibrate

Run on the Raspberry Pi, with `physical_robot.launch.py` running and teleop and navigation
off. The tool shows each old and new value and asks before saving.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42
python3 tools/calibrate.py wheels  # wheels lifted: IMU bias, encoder ticks, top speed
python3 tools/calibrate.py ranges  # object 0.50 m ahead: ToF and ultrasonic bias
python3 tools/calibrate.py floor   # on the floor: wheel radius and separation
```

After each stage that saves, run `colcon build`, source `install/setup.bash` again and
restart the launch. Do `wheels` before `floor`. One bias is shared by all three ultrasonics.

## Check the hardware

Lift the wheels and leave laptop navigation off.

| Check | Command | Expected |
|---|---|---|
| I2C devices | `i2cdetect -y 1` | `29`, `34` and `68` |
| IMU, robot still | `ros2 topic echo /imu --field angular_velocity.z` | Close to 0 |
| ToF, object at 0.50 m | `ros2 topic echo /tof/scan --field ranges` | About 0.50 |
| Ultrasonic, object at 0.50 m | `ros2 topic echo /ultrasound/front --field ranges` | About 0.50 |
| Camera | `ros2 topic hz /camera/image_raw/compressed` | About 15 Hz |
| Wheels | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"` | Both turn forward, both velocities in `/joint_states` about +1.5 rad/s |

## Where to change settings

| Setting | File |
|---|---|
| Sensor biases and ultrasonic pins | `src/autonomous_bringup/config/sensors.yaml` |
| Encoder ticks, encoder signs, motor limit, I2C device | `src/autonomous_description/urdf/shellcar_control.xacro` |
| Wheel radius and separation, command timeout | `src/autonomous_hardware/config/controller.yaml` |
| Odometry filter | `src/autonomous_bringup/config/ekf.yaml` |

## Test without the robot

```bash
export ROS_DOMAIN_ID=84
ros2 launch autonomous_bringup physical_robot.launch.py mock_hardware:=true
```

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```
