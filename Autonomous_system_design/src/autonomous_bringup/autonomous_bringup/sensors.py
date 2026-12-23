"""Direct Raspberry Pi sensor publishers, each in its own ROS process."""

from collections import deque
import errno
import math
from threading import current_thread
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range


def run(name, configure):
    rclpy.init()
    node = Node(name)
    try:
        if node.declare_parameter('mock_hardware', False).value:
            node.get_logger().warning('Mock hardware enabled, publishing synthetic readings')
            configure(node, mock=True)
        else:
            if configure(node) is False:
                return
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def sensor_timer(node, period, sample):
    def read():
        try:
            sample()
        except (OSError, RuntimeError) as error:
            node.get_logger().error(f'Sensor read failed: {error}', throttle_duration_sec=2.0)

    node.create_timer(period, read)


def read_imu(sensor):
    """Retry a transient I2C error once, always acquiring both fields together."""
    try:
        return sensor.gyro, sensor.acceleration
    except OSError as exc:
        if exc.errno not in (errno.EIO, errno.EREMOTEIO):
            raise
        time.sleep(0.001)
        return sensor.gyro, sensor.acceleration


def configure_imu(node, mock=False):
    if not mock:
        import adafruit_mpu6050
        import board
        sensor = adafruit_mpu6050.MPU6050(board.I2C())
    output = node.create_publisher(Imu, '/imu', 10)
    bias = node.declare_parameter('gyro_z_bias', 0.0).value

    def sample():
        msg = Imu()
        msg.header.frame_id = 'base_link'
        msg.orientation_covariance[0] = -1.0
        gyro = msg.angular_velocity
        accel = msg.linear_acceleration
        if mock:
            accel.z = 9.81
        else:
            rates, acceleration = read_imu(sensor)
            gyro.x, gyro.y, gyro.z = rates
            gyro.z -= bias
            accel.x, accel.y, accel.z = acceleration
        msg.header.stamp = node.get_clock().now().to_msg()
        output.publish(msg)

    sensor_timer(node, 0.01, sample)


def range_output(node, topic, frame, kind, fov, minimum, maximum):
    output = node.create_publisher(Range, topic, 5)

    def publish(distance):
        msg = Range()
        msg.header.frame_id = frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.radiation_type = kind
        msg.field_of_view = fov
        msg.min_range = minimum
        msg.max_range = maximum
        msg.range = float(distance)
        output.publish(msg)

    return publish


def configure_tof(node, mock=False):
    if not mock:
        import adafruit_vl53l0x
        import board
        sensor = adafruit_vl53l0x.VL53L0X(board.I2C(), io_timeout_s=0.2)
    bias = node.declare_parameter('tof_bias_mm', 80).value
    publish = range_output(node, '/tof/range', 'TOF_Link', Range.INFRARED,
                           math.radians(25), 0.03, 2.0)

    def sample():
        distance = 1.0 if mock else (sensor.range - bias) / 1000.0
        if not math.isfinite(distance) or distance > 2.0:
            publish(math.nan)
            node.get_logger().warning('ToF out of range', throttle_duration_sec=5.0)
        else:
            publish(max(0.03, distance))

    sensor_timer(node, 0.1, sample)


def make_sonar(trigger, echo):
    """Capture individual GPIO Zero worker results before its queue drops missed echoes."""
    from gpiozero import DistanceSensor

    class Sonar(DistanceSensor):
        def __init__(self):
            self.latest = deque(maxlen=1)
            super().__init__(echo=echo, trigger=trigger, max_distance=4.0,
                             queue_len=1, partial=True)

        def close(self):
            # Stop pending pings before GPIO Zero releases the trigger pin.
            worker = getattr(self, '_queue', None)
            if worker and worker.is_alive() and worker is not current_thread():
                worker.stop()
            super().close()

        def _read(self):
            fraction = super()._read()
            distance = None if fraction is None else fraction * self.max_distance
            self.latest.append((time.monotonic(), distance))
            return fraction

    return Sonar()


def configure_sonar(node, mock=False):
    if not mock:
        pins = node.declare_parameter('trigger_echo_bcm', [-1] * 6).value
        if list(pins) == [-1] * 6:
            node.get_logger().warning('Sonar disabled until trigger_echo_bcm is set')
            return False
        if len(pins) != 6 or len(set(pins)) != 6 or not set(pins) <= set(range(4, 28)):
            raise ValueError('Choose six distinct BCM pins from 4 through 27 in sensors.yaml')
        bias_m = node.declare_parameter('ultrasonic_bias_mm', 0).value / 1000.0

    for index, location in enumerate(('front_left', 'front', 'front_right')):
        sensor = None
        if not mock:
            trigger, echo = pins[2 * index:2 * index + 2]
            sensor = make_sonar(trigger, echo)
        publish = range_output(node, '/ultrasound/' + location, f'ult{index + 1}_Link',
                               Range.ULTRASOUND, math.radians(30), 0.02, 4.0)

        def sample(device=sensor, output=publish, side=location):
            if mock:
                output(1.0)
                return
            try:
                stamp, distance = device.latest.pop()
            except IndexError:
                return  # No new ping. Never refresh an old measurement.
            if (distance is None or not 0.0 <= distance <= 4.0
                    or time.monotonic() - stamp > 0.2):
                output(math.nan)
                node.get_logger().warning(f'Invalid sonar echo: {side}', throttle_duration_sec=3.0)
            else:
                output(max(0.02, distance - bias_m))

        node.create_timer(0.2, sample)


def imu():
    run('mpu6050', configure_imu)


def tof():
    run('vl53l0x', configure_tof)


def sonar():
    run('ultrasonic', configure_sonar)
