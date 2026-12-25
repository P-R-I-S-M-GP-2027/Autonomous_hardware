#!/usr/bin/env python3
"""Guided robot calibration. Run on the Raspberry Pi with physical_robot.launch.py running.

calibrate.py wheels   wheels LIFTED: IMU bias, encoder ticks and direction, top speed
calibrate.py ranges   object 0.50 m ahead of the ToF and center ultrasonic sensors
calibrate.py floor    robot on the FLOOR: wheel radius, then wheel separation

Do "wheels" first. After saving, rebuild and restart the launch before the next stage.
"""

import argparse
import math
from pathlib import Path
import re
import statistics
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, LaserScan

SRC = Path(__file__).resolve().parent.parent / 'src'
XACRO = 'autonomous_description/urdf/shellcar_control.xacro'
CONTROLLER = 'autonomous_hardware/config/controller.yaml'
SENSORS = 'autonomous_bringup/config/sensors.yaml'
WHEELS = ('left_wheel_joint', 'right_wheel_joint')
# setting: (file, pattern whose second group is the value)
SETTINGS = {
    'ticks': (XACRO, r'(name="enc_ticks_per_rev" value=")([^"]+)'),
    'cap': (XACRO, r'(name="max_ticks_per_frame" value=")([^"]+)'),
    'left_sign': (XACRO, r'(name="left_encoder_sign" value=")([^"]+)'),
    'right_sign': (XACRO, r'(name="right_encoder_sign" value=")([^"]+)'),
    'radius': (CONTROLLER, r'(\n    wheel_radius: )([\d.]+)'),
    'separation': (CONTROLLER, r'(\n    wheel_separation: )([\d.]+)'),
    'gyro': (SENSORS, r'(gyro_z_bias: )([-\d.]+)'),
    'tof_mm': (SENSORS, r'(tof_bias_mm: )([-\d]+)'),
    'sonar': (SENSORS, r'(ultrasonic_bias_m: )([-\d.]+)'),
}


def setting(name):
    path, pattern = SETTINGS[name]
    found = re.findall(pattern, (SRC / path).read_text())
    if len(found) != 1:
        sys.exit(f'Expected one {name} setting in {path}, found {len(found)}')
    return float(found[0][1])


def save(changes):
    print('\nResults:')
    for name, value in changes.items():
        print(f'  {name}: {setting(name):g} -> {value}')
    if input('Save these to the source files? [y/N] ').strip().lower() != 'y':
        print('Nothing saved.')
        return
    for name, value in changes.items():
        path, pattern = SETTINGS[name]
        text = (SRC / path).read_text()
        (SRC / path).write_text(re.sub(pattern, lambda m: m[1] + str(value), text))
    print('Saved. Run "colcon build", source install/setup.bash and restart the launch.')


def number(prompt):
    while True:
        try:
            value = float(input(prompt))
            if math.isfinite(value) and value > 0:
                return value
        except ValueError:
            pass
        print('Enter a number above 0.')


class Robot(Node):
    def __init__(self):
        super().__init__('calibrate')
        self.gyro, self.joints, self.pose = [], None, None
        self.ranges = {'/tof/scan': [], '/ultrasound/front': []}
        self.fresh = 0.0
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        qos = qos_profile_sensor_data
        self.create_subscription(
            Imu, '/imu', lambda m: self.gyro.append(m.angular_velocity.z), qos)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos)
        for topic, values in self.ranges.items():
            self.create_subscription(
                LaserScan, topic, lambda m, v=values: v.append(m.ranges[0]), qos)

    def on_joints(self, msg):
        if all(w in msg.name for w in WHEELS):
            order = [msg.name.index(w) for w in WHEELS]
            self.joints = ([msg.position[i] for i in order], [msg.velocity[i] for i in order])
            self.fresh = time.monotonic()

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        if self.pose:
            step = yaw - self.pose[2]
            yaw = self.pose[2] + math.atan2(math.sin(step), math.cos(step))
        self.pose = (p.x, p.y, yaw)

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def ready(self, moving=True):
        self.wait(3.0)
        end = time.monotonic() + 10.0
        while moving and (self.joints is None or self.pose is None) and time.monotonic() < end:
            self.wait(0.2)
        if moving and (self.joints is None or self.pose is None):
            sys.exit('No /joint_states or /odom. Is physical_robot.launch.py running?')
        others = [i.node_name for i in self.get_publishers_info_by_topic('/cmd_vel')
                  if i.node_name != self.get_name()]
        if moving and others:
            sys.exit(f'Stop these first, they also drive the robot: {", ".join(others)}')

    def stop(self):
        for _ in range(10):
            self.pub.publish(Twist())
            self.wait(0.05)

    def drive(self, linear, angular, done, timeout):
        """Drive until done() is true. Returns False on timeout."""
        msg = Twist()
        msg.linear.x, msg.angular.z = float(linear), float(angular)
        start = self.fresh = time.monotonic()
        while not done():
            now = time.monotonic()
            if now - self.fresh > 0.5:
                self.stop()
                sys.exit('Wheel feedback stopped, so the motors were stopped.')
            if now - start > timeout:
                return False
            self.pub.publish(msg)
            self.wait(0.05)
        return True


def wheels(robot, args):
    input('LIFT both wheels, mark each tyre with tape, keep the robot still. Press Enter. ')
    robot.ready()
    changes = {}
    robot.gyro.clear()
    print('Measuring the IMU for 5 s, do not touch the robot...')
    robot.wait(5.0)
    if len(robot.gyro) < 50:
        print('Not enough IMU data, gyro bias skipped.')
    elif statistics.pstdev(robot.gyro) > 0.05:
        print('The IMU was moving or noisy, gyro bias skipped.')
    else:
        changes['gyro'] = round(setting('gyro') + statistics.mean(robot.gyro), 4)

    old_ticks, radius = setting('ticks'), setting('radius')
    input(f'Count the turns of EACH wheel (about {args.turns:g}). Press Enter to start. ')
    start = list(robot.joints[0])
    robot.drive(
        0.05, 0.0,
        lambda: max(abs(a - b) for a, b in zip(robot.joints[0], start))
        >= args.turns * math.tau,
        timeout=args.turns * 9.0)
    robot.stop()
    robot.wait(0.5)
    moved = [a - b for a, b in zip(robot.joints[0], start)]
    print(f'Encoders moved: left {moved[0]:.2f} rad, right {moved[1]:.2f} rad')
    if min(map(abs, moved)) < 1.0:
        sys.exit('An encoder barely moved. Check that motor and encoder wiring.')
    counted = [number(f'Turns counted on the {side} wheel (e.g. 10.25): ')
               for side in ('left', 'right')]
    ticks = [old_ticks * abs(m) / (math.tau * c) for m, c in zip(moved, counted)]
    print(f'Ticks per turn: left {ticks[0]:.1f}, right {ticks[1]:.1f}')
    if abs(ticks[0] - ticks[1]) > 0.03 * max(ticks):
        sys.exit('The wheels differ by more than 3%. Repeat and count carefully.')
    new_ticks = round(sum(ticks) / 2)
    changes['ticks'] = new_ticks
    for side, distance in zip(('left', 'right'), moved):
        if distance < 0:
            print(f'The {side} encoder counts backwards. Confirm that wheel turned FORWARD.')
            if input('Did it turn forward? [y/N] ').strip().lower() == 'y':
                changes[side + '_sign'] = -int(setting(side + '_sign'))
            else:
                sys.exit('The motor runs backwards. Swap its two motor wires, then repeat.')

    input('Top speed test: wheels still lifted, hands clear. Press Enter. ')
    # The driver converts commands with the old tick value, so correct to real speed.
    scale = old_ticks / new_ticks
    best = 0.0
    limited = False
    for target in (0.2, 0.4, 0.6, 0.8, 1.0):
        begin = time.monotonic()
        speeds = []

        def sample():
            elapsed = time.monotonic() - begin
            if elapsed > 1.2:
                speeds.append(min(abs(v) for v in robot.joints[1]))
            return elapsed > 2.2

        robot.drive(target, 0.0, sample, timeout=5.0)
        speed = statistics.mean(speeds) * radius
        best = max(best, speed * scale)
        print(f'  commanded {target:.1f}, slower wheel {speed:.2f} m/s')
        if speed < 0.93 * target:
            limited = True
            break
    robot.stop()
    frame = math.tau * radius * 100.0 / new_ticks  # m/s for one tick per 10 ms
    old_cap_speed = setting('cap') * math.tau * radius * 100.0 / old_ticks
    if limited and best < 0.93 * old_cap_speed:
        print('The wheels stopped following the command: motor limit, or an old cap on the Pi.')
        changes['cap'] = max(1, math.floor(best / frame))
    else:
        changes['cap'] = max(1, min(127, round(old_cap_speed / frame)))
    turn = 1.0 if best > 0.45 else 0.5
    print(f'Top speed, lifted: {best:.2f} m/s (lower on the floor). '
          f'Teleop: speed:={max(0.05, 0.85 * best - 0.0865 * turn):.2f} turn:={turn}')
    save(changes)


def ranges(robot, args):
    input('Put a flat object exactly 0.50 m from the ToF and center ultrasonic. Press Enter. ')
    robot.ready(moving=False)
    for values in robot.ranges.values():
        values.clear()
    robot.wait(6.0)
    changes = {}
    for topic, name, unit in (('/tof/scan', 'tof_mm', 1000), ('/ultrasound/front', 'sonar', 1)):
        good = [v for v in robot.ranges[topic] if math.isfinite(v)]
        if len(good) < 10:
            print(f'{topic}: not enough readings, skipped.')
            continue
        error = statistics.median(good) - 0.5
        print(f'{topic}: median {0.5 + error:.3f} m')
        if abs(error) > 0.15:
            print('  More than 15 cm off. Check the target and wiring. Skipped.')
            continue
        value = setting(name) + error * unit
        changes[name] = round(value) if unit == 1000 else round(value, 3)
    if changes:
        save(changes)


def floor(robot, args):
    input('Robot on the FLOOR, 2 m clear ahead, start position marked. Press Enter. ')
    robot.ready()
    x, y, _ = robot.pose
    robot.drive(0.1, 0.0, lambda: math.hypot(robot.pose[0] - x, robot.pose[1] - y) >= 1.0, 15.0)
    robot.stop()
    odom = math.hypot(robot.pose[0] - x, robot.pose[1] - y)
    if odom < 0.5:
        sys.exit('The robot did not drive far enough to measure.')
    print(f'Odometry: {odom:.3f} m')
    ratio = number('Distance really driven, in metres: ') / odom
    if not 0.8 < ratio < 1.25:
        sys.exit('More than 20% off. Check the measurement and run "wheels" first.')

    input('Mark the heading. The robot will spin LEFT about 3 turns. Press Enter. ')
    yaw = robot.pose[2]
    robot.drive(0.0, 0.8, lambda: abs(robot.pose[2] - yaw) >= 3 * math.tau, 40.0)
    robot.stop()
    turns = abs(robot.pose[2] - yaw) / math.tau
    if turns < 1.0:
        sys.exit('The robot did not turn far enough to measure.')
    print(f'Odometry: {turns:.3f} turns')
    real = number('Turns really made (e.g. 2.9): ')
    # A larger radius also makes the same wheel motion turn the robot further.
    separation = setting('separation') * ratio * turns / real
    if not 0.8 < separation / setting('separation') < 1.25:
        sys.exit('More than 20% off. Repeat the turn count.')
    save({'radius': round(setting('radius') * ratio, 5), 'separation': round(separation, 4)})


def main():
    global SRC
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('stage', choices=('wheels', 'ranges', 'floor'))
    parser.add_argument('--turns', type=float, default=10.0)
    parser.add_argument('--src', type=Path, default=SRC, help='workspace src folder')
    args = parser.parse_args()
    SRC = args.src
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    robot = Robot()
    try:
        {'wheels': wheels, 'ranges': ranges, 'floor': floor}[args.stage](robot, args)
    except (KeyboardInterrupt, EOFError):
        print('\nCancelled.')
    finally:
        if args.stage != 'ranges':
            robot.stop()
        robot.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
