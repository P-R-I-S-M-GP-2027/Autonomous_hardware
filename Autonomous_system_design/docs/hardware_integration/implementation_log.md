# Autonomous Robot Hardware Integration

## Objective
Implement a ROS 2 differential-drive hardware controller
for the autonomous robot using an ESP32.

## Reference
EDGES hardware integration workflow.

## Planned architecture
Lane Follower
    -> diff_drive_controller
    -> ros2_control hardware interface
    -> ESP32 communication layer
    -> Motor drivers
    -> Wheels

Encoder feedback:
ESP32
    -> Communication layer
    -> Hardware interface
    -> diff_drive_controller
    -> Odometry

## Robot parameters
Wheel radius: 0.033 m
Wheel separation: 0.13694 m

Left wheel joint: left_wheel_joint
Right wheel joint: right_wheel_joint

## Implementation decisions
- Preserve the existing Gazebo simulation.
- Develop a separate physical hardware integration.
- Keep ESP32 communication isolated from the ROS 2 controller.
- Confirm serial protocol against the reference implementation.
- Do not assume micro-ROS is required.

## Progress
- [x] Project structure created
- [ ] Serial communication layer
- [ ] Wheel conversion utilities
- [ ] ros2_control hardware plugin
- [ ] Physical robot description
- [ ] Controller configuration
- [ ] ESP32 firmware integration
- [ ] Build and validation
