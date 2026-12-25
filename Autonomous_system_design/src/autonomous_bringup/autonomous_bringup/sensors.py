"""Direct Raspberry Pi sensor publishers, each in its own ROS process."""

import math
import signal
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan

# Nearer readings are raised to this so they still count as an obstacle.
MINIMUM_RANGE = 0.05
SPEED_OF_SOUND = 343.0
# A sonar failing this many times in a row is rested, because pings from a badly
# wired sensor disturb the IMU. One ping per rest period checks for a repair.
SONAR_FAILURES = 15
SONAR_REST = 5.0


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
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Ctrl+C arrives from the terminal and from ros2 launch. Finish cleanup once.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


def sensor_timer(node, period, sample):
    def read():
        try:
            sample()
        except (OSError, RuntimeError) as error:
            node.get_logger().error(f'Sensor read failed: {error}', throttle_duration_sec=2.0)

    node.create_timer(period, read)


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
        gyro.x, gyro.y, gyro.z = (0.0, 0.0, 0.0) if mock else sensor.gyro
        if not mock:
            gyro.z -= bias
        accel.x, accel.y, accel.z = (0.0, 0.0, 9.81) if mock else sensor.acceleration
        msg.header.stamp = node.get_clock().now().to_msg()
        output.publish(msg)

    sensor_timer(node, 0.01, sample)


def range_output(node, topic, frame, fov, maximum):
    """Publish single-beam scans, the type used by the navigation nodes."""
    output = node.create_publisher(LaserScan, topic, 5)

    def publish(distance):
        msg = LaserScan()
        msg.header.frame_id = frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.angle_increment = fov  # Beam width. The only beam points straight ahead.
        msg.range_min = MINIMUM_RANGE
        msg.range_max = maximum
        # Infinity means nothing in range and shows that the sensor is alive.
        msg.ranges = [math.inf if distance >= maximum else max(MINIMUM_RANGE, distance)]
        output.publish(msg)

    return publish


def configure_tof(node, mock=False):
    if not mock:
        import adafruit_vl53l0x
        import board
        sensor = adafruit_vl53l0x.VL53L0X(board.I2C(), io_timeout_s=0.2)
    bias = node.declare_parameter('tof_bias_mm', 80).value
    publish = range_output(node, '/tof/scan', 'TOF_Link', math.radians(25), 2.0)

    def sample():
        publish(1.0 if mock else (sensor.range - bias) / 1000.0)

    sensor_timer(node, 0.1, sample)


class Sonar:
    """One ultrasonic sensor, timed by the kernel edge timestamps."""

    def __init__(self, gpio, chip, trigger, echo):
        self.gpio, self.chip, self.trigger, self.echo = gpio, chip, trigger, echo
        self.rise = self.fall = None
        self.stuck = False
        gpio.gpio_claim_output(chip, trigger, 0)
        gpio.gpio_claim_alert(chip, echo, gpio.BOTH_EDGES)
        self.callback = gpio.callback(chip, echo, gpio.BOTH_EDGES, self.edge)

    def edge(self, chip, pin, level, stamp):
        # Only the first pulse is the echo. Later ones are noise.
        if level == 1 and self.rise is None:
            self.rise = stamp
        elif level == 0 and self.rise is not None and self.fall is None:
            self.fall = stamp

    def fire(self):
        self.rise = self.fall = None
        self.stuck = self.gpio.gpio_read(self.chip, self.echo) == 1
        if not self.stuck:
            self.gpio.gpio_write(self.chip, self.trigger, 1)
            time.sleep(0.00002)
            self.gpio.gpio_write(self.chip, self.trigger, 0)

    def distance(self):
        """Return metres, or infinity when the pulse was sent but nothing reflected it."""
        if self.stuck:
            raise RuntimeError('echo pin is always high, check its power and wiring')
        rise, fall = self.rise, self.fall
        if rise is None:
            raise RuntimeError('no echo pulse, check its power and wiring')
        return math.inf if fall is None else (fall - rise) * 1e-9 * SPEED_OF_SOUND / 2


def configure_sonar(node, mock=False):
    names = ('front_left', 'front', 'front_right')
    if not mock:
        pins = node.declare_parameter('trigger_echo_bcm', [-1] * 6).value
        if list(pins) == [-1] * 6:
            node.get_logger().warning('Sonar disabled until trigger_echo_bcm is set')
            return False
        if len(pins) != 6 or len(set(pins)) != 6 or not set(pins) <= set(range(4, 28)):
            raise ValueError('Choose six distinct BCM pins from 4 through 27 in sensors.yaml')
        import lgpio
        bias = node.declare_parameter('ultrasonic_bias_m', 0.01).value
        chip = lgpio.gpiochip_open(0)
        sonars = [Sonar(lgpio, chip, *pins[2 * i:2 * i + 2]) for i in range(3)]

    outputs = [range_output(node, '/ultrasound/' + name, f'ult{index + 1}_Link',
                            math.radians(30), 4.0) for index, name in enumerate(names)]
    active = 2
    fired = False
    failures = [0, 0, 0]
    rest_until = [-math.inf] * 3
    last_error = [-math.inf] * 3

    def sample():
        """Read the sensor fired last time, then fire the next, so echoes never mix."""
        nonlocal active, fired
        now = time.monotonic()
        if fired:
            try:
                outputs[active](1.0 if mock else sonars[active].distance() - bias)
                failures[active] = 0
            except RuntimeError as error:
                # Publish nothing, so navigation sees this sensor as missing.
                failures[active] += 1
                if failures[active] >= SONAR_FAILURES:
                    rest_until[active] = now + SONAR_REST
                if now - last_error[active] >= SONAR_REST:
                    last_error[active] = now
                    node.get_logger().error(f'Ultrasonic {names[active]}: {error}')
        active = (active + 1) % 3
        fired = now >= rest_until[active]
        if fired and not mock:
            sonars[active].fire()

    # Three sensors in turn give each one 5 Hz.
    node.create_timer(0.2 / 3, sample)


def imu():
    run('mpu6050', configure_imu)


def tof():
    run('vl53l0x', configure_tof)


def sonar():
    run('ultrasonic', configure_sonar)
