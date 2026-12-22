#!/usr/bin/python3
"""Single owner of the ESP32 serial port for ROS 2."""
import glob
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Int32MultiArray
import serial


def values(line):
    data = list(map(float, line.split()))
    if len(data) != 6 or not all(map(math.isfinite, data)):
        raise ValueError(f'Invalid sensor reply {line!r}')
    return data


class Bridge(Node):
    def __init__(self):
        super().__init__('esp_bridge')
        self.link = None
        self.target = (0, 0)
        self.deadline = 0
        self.names = ['us1', 'us2', 'us3', 'tof', 'yaw', 'gyro_z']
        self.outputs = [self.create_publisher(Float32, name, 5) for name in self.names]
        self.joints = self.create_publisher(JointState, 'joint_states', 5)

    def ask(self, command):
        self.link.write((command + '\r').encode('ascii'))
        line = self.link.read_until(b'\n', 160)
        if not line.endswith(b'\n'):
            raise TimeoutError(f'Incomplete ESP reply to {command!r}: {line!r}')
        return line.decode('ascii').strip()

    def connect(self):
        param = lambda name, default: self.declare_parameter(name, default).value
        port = param('port', '')
        if not port:
            ports = glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
            if len(ports) != 1:
                raise RuntimeError(f'Specify -p port:=/dev/ttyACM0. Found {ports}')
            port = ports[0]
        self.link = serial.Serial(port, 115200, timeout=.2, write_timeout=.2, exclusive=True)
        # Native USB CDC may enumerate before the sketch finishes sensor setup.
        for attempt in range(12):
            time.sleep(.5)
            self.link.reset_input_buffer()
            try:
                reply = self.ask('b')
            except (TimeoutError, UnicodeDecodeError) as exc:
                reason = str(exc)
                continue
            if reply == '115200':
                break
            reason = f'unexpected baud reply {reply!r}'
        else:
            raise RuntimeError(
                f'{port}: ESP handshake failed after 12 attempts ({reason}). '
                'Check native USB, CDC on boot, installed sketch and other serial readers.')
        status = self.ask('s')
        if not status.startswith('hiwonder='):
            raise RuntimeError('Expected Hiwonder firmware')
        values(self.ask('d'))
        rate = 60
        ticks = param('ticks_per_rev', 896)
        radius = param('wheel_radius', 0.03425)
        self.half_track = param('wheel_separation', 0.173) / 2
        self.limit = param('max_ticks', 10)
        drive = param('enable_drive', False)
        if ticks <= 0 or min(radius, self.half_track, self.limit) <= 0:
            raise ValueError('Invalid wheel geometry or command limit')
        self.step = math.tau / ticks
        self.raw = self.create_publisher(Int32MultiArray, 'encoder_ticks', 5)
        self.get_logger().info(f'{port} at 115200, {rate} Hz firmware, drive={drive}')
        if drive:
            if 'hiwonder=OK' not in status:
                raise RuntimeError(status)
            self.scale = 1 / (radius * self.step * rate)
            self.motor(0, 0)
            self.create_subscription(Twist, 'cmd_vel', self.command, 1)
        self.drive = drive
        self.create_timer(.04, self.poll)

    def motor(self, left, right):
        if self.ask(f'm {left} {right}') != 'OK':
            raise RuntimeError('Motor command rejected')

    def command(self, msg):
        v, w = msg.linear.x, msg.angular.z * self.half_track
        wheels = [(v - w) * self.scale, (v + w) * self.scale]
        self.target = (0, 0)
        if all(map(math.isfinite, wheels)):
            divisor = max(1, max(map(abs, wheels)) / self.limit)
            self.target = tuple(round(x / divisor) for x in wheels)
        self.deadline = time.monotonic() + .3

    def poll(self):
        if self.drive:
            self.motor(*(self.target if time.monotonic() < self.deadline else (0, 0)))
        left, right = map(int, self.ask('e').split())
        self.raw.publish(Int32MultiArray(data=[left, right]))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_wheel_joint', 'right_wheel_joint']
        msg.position = [left * self.step, right * self.step]
        self.joints.publish(msg)
        data = values(self.ask('d'))
        for pub, number in zip(self.outputs, data):
            pub.publish(Float32(data=number))


def main():
    rclpy.init()
    node = Bridge()
    try:
        node.connect()
        rclpy.spin(node)
    except (RuntimeError, serial.SerialException, ValueError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1) from None
    except KeyboardInterrupt:
        pass
    finally:
        if node.link:
            try:
                if getattr(node, 'drive', False):
                    node.motor(0, 0)
            finally:
                node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
