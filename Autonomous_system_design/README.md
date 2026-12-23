# Autonomous Shell Car System

For the current Raspberry Pi robot and mock tests, see the
[standalone drive and sensor setup](docs/hardware_integration/implementation_log.md).
The physical launch accepts Twist on `/cmd_vel` directly.

## Historical simulation setup

ROS 2 simulation and autonomous navigation system for a small differential-drive shell car. The system runs in Gazebo Sim, publishes sensor data through `ros_gz_bridge`, detects lane tape with the camera, detects obstacles with camera/LiDAR fusion, and publishes velocity commands to the simulated robot.

## System Overview

The default launch starts the following components:

1. Gazebo Sim with the custom world.
2. `robot_state_publisher` with the Xacro robot model.
3. `ros_gz_bridge` for clock, TF, odometry, camera, LiDAR, and velocity topics.
4. `ros_gz_sim create` to spawn `shell_car` from `/robot_description`.
5. RViz with the project's saved configuration.
6. `autonomous_nav/lane_follower` for lane following and obstacle avoidance.

The robot starts near `x = -4.5` in the world. The world contains two black lane tapes and two red static obstacles.

## Packages

### `autonomous_description`

Contains the robot and simulation assets:

- `urdf/shellcarlaunch.urdf.xacro`: top-level Xacro file.
- `urdf/shellcar.xacro`: chassis, wheels, caster, links, joints, masses, and inertias.
- `urdf/camera.xacro`: camera link and Gazebo camera sensor.
- `urdf/lidar.xacro`: LiDAR link and Gazebo GPU LiDAR sensor.
- `urdf/gazebo.xacro`: Gazebo-specific robot plugins and drive configuration.
- `worlds/model.sdf`: floor, lane markings, walls, lights, and obstacles.
- `rviz/urdf.rviz`: RViz display configuration.
- `meshes/`: robot STL meshes.

### `autonomous_bringup`

Contains the main launch file and runtime configuration:

- `launch/shellcar_gazebo.launch.py`: starts the complete simulation.
- `config/gazebo.yaml`: Gazebo-to-ROS and ROS-to-Gazebo topic bridges.
- `config/config.yaml`: parameters for `lane_follower_node`.

### `autonomous_nav`

Contains the autonomous control node:

- `autonomous_nav/lane_follower.py`: camera lane detection, obstacle detection, lane switching, and velocity control.
- `lane_follower`: supported console executable.

## Node Functions

| Node | Package | Function |
|---|---|---|
| Gazebo Sim | `ros_gz_sim` | Simulates physics, sensors, the world, and the robot. |
| `robot_state_publisher` | `robot_state_publisher` | Publishes TF transforms from the Xacro robot description and joint states. |
| `create` | `ros_gz_sim` | Spawns `shell_car` using the `robot_description` topic. |
| `parameter_bridge` | `ros_gz_bridge` | Converts selected Gazebo topics to ROS 2 topics and sends `/cmd_vel` from ROS 2 to Gazebo. |
| `rviz2` | `rviz2` | Displays the robot model, TF tree, and LiDAR scan. |
| `lane_follower_node` | `autonomous_nav` | Detects lane tape, calculates steering, detects obstacles, changes lanes, and publishes `Twist` commands. |

## `lane_follower_node` Behavior

### Image processing

The node subscribes to `/camera/image_raw` and:

1. Converts the ROS image to an OpenCV BGR image.
2. Converts it to grayscale and applies Gaussian blur.
3. Thresholds dark pixels to detect the black lane tape.
4. Restricts detection to the lower half of the image.
5. Finds lane tape blobs using connected components.
6. Calculates the steering error between the image center and the selected lane target.

When `task: 1`, the target is the center of all detected lane pixels. When `task: 2`, the node tracks the selected left or right tape and maintains an estimate of the other tape during a lane change.

### Steering

The node publishes `geometry_msgs/msg/Twist` on `/cmd_vel`.

- Forward speed is `linear_speed`.
- Steering is proportional to the image error using `kp`.
- During a lane change it uses `lane_change_speed` and `lane_change_kp`.
- Angular velocity is limited by `max_angular`.
- If no lane is detected, the robot is stopped.

### Obstacle detection and lane switching

The default configuration uses camera/LiDAR fusion:

- The camera identifies a sufficiently large colored object in the current lane.
- LiDAR confirms that an object is within `obstacle_dist` meters.
- The detection must remain true for `obstacle_confirm_frames` frames.
- The node switches between the left and right lane.
- It slows down when an obstacle is seen within `obstacle_slow_dist`.
- A lane change ends when the target error is small enough, or after `lane_change_timeout` seconds.
- After two obstacles have been passed, no further automatic lane changes are requested.

The debug image is published on `/camera/lane_debug`.

## Topics

| ROS 2 topic | Type | Direction | Purpose |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo -> ROS | Simulation time. |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo -> ROS | Camera image used by lane and obstacle detection. |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo -> ROS | LiDAR obstacle distance measurement. |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo -> ROS | Robot odometry. |
| `/tf` | `tf2_msgs/msg/TFMessage` | Gazebo -> ROS | Gazebo pose transforms. |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo -> ROS | Wheel joint state data. |
| `/robot_description` | `std_msgs/msg/String` | ROS internal | URDF description used by RViz and the spawner. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS -> Gazebo | Motion command from the controller. |
| `/camera/lane_debug` | `sensor_msgs/msg/Image` | ROS internal | Camera image with lane and obstacle overlays. |

## Requirements

The environment must provide:

- ROS 2 with `ament`, `launch`, `launch_ros`, `robot_state_publisher`, and `rviz2`.
- Gazebo Sim and `ros_gz_sim`.
- `ros_gz_bridge`.
- `xacro`.
- Python packages used by the navigation node: `numpy`, `opencv-python`, and `cv_bridge`.

The launch file uses ROS 2 simulation time, so all nodes that consume sensor data should use `/clock` and `use_sim_time: true`.

## Build

From the workspace root:

```bash
cd /home/nouran/Autonomous_system_design
source /opt/ros/<your_ros2_distribution>/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Replace `<your_ros2_distribution>` with the installed ROS 2 distribution, for example `jazzy`.

If dependencies are missing, install the matching ROS 2 packages for Gazebo Sim, `ros_gz`, RViz, Xacro, robot state publisher, and `cv_bridge` before building.

## Launch the Complete System

Always launch through ROS 2 so package paths and the installed launch files are resolved correctly:

```bash
cd /home/nouran/Autonomous_system_design
source /opt/ros/<your_ros2_distribution>/setup.bash
source install/setup.bash
ros2 launch autonomous_bringup shellcar_gazebo.launch.py
```

Do not run the launch file as a normal Python script. Direct execution does not provide the normal ROS 2 launch environment and can cause package lookup or launch-context errors.

Stop the system with `Ctrl+C`.

## Useful Inspection Commands

Run these in a second terminal after sourcing both setup files:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /cmd_vel
ros2 topic hz /camera/image_raw
ros2 topic hz /scan
ros2 topic echo /odom
ros2 param list /lane_follower_node
```

To inspect the controller output visually, add an Image display in RViz for `/camera/lane_debug`. The included RViz file currently displays the robot model, TF, and `/scan`.

## Configuration

Edit `src/autonomous_bringup/config/config.yaml`, then rebuild and source the workspace:

```bash
colcon build --symlink-install --packages-select autonomous_bringup
source install/setup.bash
```

Important parameters include:

| Parameter | Default | Meaning |
|---|---:|---|
| `task` | `2` | `1` for basic lane following; `2` for obstacle avoidance. |
| `start_lane` | `right` | Initial lane target. |
| `obstacle_fusion` | `true` | Camera sees the obstacle and LiDAR measures its distance. |
| `obstacle_sensor` | `lidar` | Sensor used when fusion is disabled. |
| `linear_speed` | `0.5` | Normal forward speed in m/s. |
| `lane_change_speed` | `0.2` | Forward speed during lane changes in m/s. |
| `kp` | `0.005` | Normal proportional steering gain. |
| `lane_change_kp` | `0.008` | Lane-change steering gain. |
| `obstacle_dist` | `0.45` | LiDAR distance that triggers a lane change in meters. |
| `obstacle_slow_dist` | `0.8` | Distance at which fusion mode slows the robot. |
| `sat_thresh`, `val_thresh` | `80`, `40` | HSV thresholds for colored obstacle detection. |
| `min_lane_area` | `150` | Minimum lane-tape blob area in pixels squared. |
| `max_angular` | `1.2` | Maximum angular velocity in rad/s. |

Keep the YAML top-level key as `lane_follower_node`; it must match the node name in the launch file. YAML types also matter: use decimal values for floating-point parameters and integer values for integer parameters.

## Troubleshooting

### Package not found

Source the ROS 2 installation and workspace in the same terminal:

```bash
source /opt/ros/<your_ros2_distribution>/setup.bash
source install/setup.bash
```

Then rebuild if source files or package installation files changed.

### Robot or world assets are missing

The description package installs `meshes`, `urdf`, `rviz`, and `worlds`. Rebuild `autonomous_description` and source the workspace:

```bash
colcon build --symlink-install --packages-select autonomous_description
source install/setup.bash
```

### Controller does not move

Check that `/camera/image_raw` is publishing, that `/scan` is publishing, and that `/cmd_vel` has a subscriber:

```bash
ros2 topic hz /camera/image_raw
ros2 topic hz /scan
ros2 topic info /cmd_vel
```

The controller stops when it cannot detect lane tape. Adjust the image thresholds or lane geometry in `config.yaml` and the world/camera configuration if the lane is not visible.

### Obstacle is not detected

In fusion mode, both conditions are required: the camera must detect a colored obstacle in the lane and LiDAR must measure it within `obstacle_dist`. Check the `/camera/lane_debug` image, LiDAR output, `obstacle_band_px`, `vision_near_y`, HSV thresholds, and `obstacle_half_width`.

### Stale `adaptive_controller` executable

`autonomous_nav/setup.py` contains an `adaptive_controller` entry point referring to `pure_pursuit_controller.py`, but that source file is not present in the current workspace. Use `lane_follower` and the provided bringup launch file. Remove or restore that entry point before attempting to use `adaptive_controller`.

## Project Status

The documented launch path is the integrated Gazebo, bridge, robot description, RViz, and lane follower workflow. Generated `build/`, `install/`, and `log/` directories are build artifacts; the source of truth is under `src/`.
