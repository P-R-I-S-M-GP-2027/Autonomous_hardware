import math
from pathlib import Path
import sys
from unittest.mock import MagicMock

from autonomous_bringup import sensors
import pytest
import yaml


def echo(edge, distance):
    """Send the edges of an echo pulse for this distance."""
    edge(0, 0, 1, 1000)
    edge(0, 0, 0, 1000 + round(2e9 * distance / sensors.SPEED_OF_SOUND))


def test_sensor_messages(monkeypatch):
    node = MagicMock()
    params = {'trigger_echo_bcm': [4, 5, 6, 7, 10, 11], 'gyro_z_bias': 0.1,
              'ultrasonic_bias_m': 0.01, 'tof_bias_mm': 80}
    node.declare_parameter.side_effect = lambda key, default: MagicMock(
        value=params.get(key, default))
    node.get_clock().now().to_msg.return_value = sensors.Imu().header.stamp
    for module in ('board', 'adafruit_mpu6050', 'adafruit_vl53l0x', 'lgpio'):
        monkeypatch.setitem(sys.modules, module, MagicMock())

    import adafruit_mpu6050
    import adafruit_vl53l0x
    import lgpio

    imu = adafruit_mpu6050.MPU6050.return_value
    imu.gyro = (0.0, 0.0, 0.3)
    imu.acceleration = (0.0, 0.0, 9.8)
    adafruit_vl53l0x.VL53L0X.return_value.range = 580
    lgpio.gpio_read.return_value = 0
    sensors.configure_imu(node)
    sensors.configure_tof(node)
    sensors.configure_sonar(node)
    imu_timer, tof_timer, sonar_timer = [
        call.args[1] for call in node.create_timer.call_args_list]
    imu_timer()
    tof_timer()
    sonar_timer()
    for call in lgpio.callback.call_args_list:
        echo(call.args[3], 0.7)
        sonar_timer()
    messages = [call.args[0] for call in node.create_publisher.return_value.publish.call_args_list]
    assert messages[0].angular_velocity.z == pytest.approx(0.2)
    assert [msg.ranges[0] for msg in messages[1:]] == pytest.approx([0.5, 0.69, 0.69, 0.69])
    assert all(isinstance(msg, sensors.LaserScan) for msg in messages[1:])
    topics = [call.args[1] for call in node.create_publisher.call_args_list]
    assert topics == ['/imu', '/tof/scan', '/ultrasound/front_left',
                      '/ultrasound/front', '/ultrasound/front_right']
    assert [msg.header.frame_id for msg in messages[2:]] == [
        'ult1_Link', 'ult2_Link', 'ult3_Link']


def test_sonar_disabled_and_invalid_wiring():
    node = MagicMock()
    node.declare_parameter.return_value.value = [-1] * 6
    assert sensors.configure_sonar(node) is False
    for pins in ([2, 3, 4, 5, 6, 7], [4, 4, 5, 6, 7, 8], [4, 5, 6, 7, 8, 28]):
        node.declare_parameter.return_value.value = pins
        with pytest.raises(ValueError):
            sensors.configure_sonar(node)
    node.create_publisher.assert_not_called()


def test_broken_sonar_does_not_block_the_others(monkeypatch):
    node = MagicMock()
    params = {'trigger_echo_bcm': [17, 27, 22, 23, 24, 25]}
    node.declare_parameter.side_effect = lambda key, default: MagicMock(
        value=params.get(key, default))
    node.get_clock().now().to_msg.return_value = sensors.Imu().header.stamp
    outputs = {}
    node.create_publisher.side_effect = lambda kind, topic, depth: outputs.setdefault(
        topic, MagicMock())
    gpio = MagicMock()
    gpio.gpio_read.side_effect = lambda chip, pin: int(pin == 27)  # Left echo is stuck.
    monkeypatch.setitem(sys.modules, 'lgpio', gpio)
    sensors.configure_sonar(node)
    tick = node.create_timer.call_args.args[1]
    _, _, right = [call.args[3] for call in gpio.callback.call_args_list]
    for _ in range(3):  # The center sensor never answers.
        tick()
    echo(right, 0.5)
    echo(right, 0.1)  # Noise after the real echo is ignored.
    tick()
    outputs['/ultrasound/front_left'].publish.assert_not_called()
    outputs['/ultrasound/front'].publish.assert_not_called()
    scan = outputs['/ultrasound/front_right'].publish.call_args.args[0]
    assert scan.ranges[0] == pytest.approx(0.49, abs=1e-3)
    errors = [call.args[0] for call in node.get_logger().error.call_args_list]
    assert ['always high' in errors[0], 'no echo pulse' in errors[1]] == [True, True]

    # A pulse without a reflection means a clear path, not a broken sensor.
    tick()
    center = gpio.callback.call_args_list[1].args[3]
    center(0, 0, 1, 1000)
    tick()
    assert outputs['/ultrasound/front'].publish.call_args.args[0].ranges[0] == math.inf


def test_sensor_recovers_after_bus_error():
    node = MagicMock()
    sample = MagicMock(side_effect=[OSError('I2C timeout'), None])
    sensors.sensor_timer(node, 0.01, sample)
    callback = node.create_timer.call_args.args[1]
    callback()
    callback()
    assert sample.call_count == 2
    node.get_logger().error.assert_called_once()


def test_configured_calibration():
    path = Path(__file__).resolve().parents[1] / 'config' / 'sensors.yaml'
    config = yaml.safe_load(path.read_text())
    assert config['mpu6050']['ros__parameters']['gyro_z_bias'] == 0.0716
    assert config['ultrasonic']['ros__parameters']['ultrasonic_bias_m'] == 0.01
    assert config['vl53l0x']['ros__parameters']['tof_bias_mm'] == 80


def test_range_limits():
    node = MagicMock()
    publish = sensors.range_output(node, '/tof/scan', 'TOF_Link', 0.4, 2.0)
    output = node.create_publisher.return_value.publish
    node.get_clock().now().to_msg.return_value = sensors.Imu().header.stamp
    for measured, expected in ((-0.02, 0.05), (0.02, 0.05), (1.0, 1.0), (8.1, math.inf)):
        publish(measured)
        scan = output.call_args.args[0]
        assert scan.ranges[0] == pytest.approx(expected)
        assert scan.angle_min == scan.angle_max == 0.0


def test_mock_imu_ignores_calibration():
    node = MagicMock()
    node.get_clock().now().to_msg.return_value = sensors.Imu().header.stamp
    node.declare_parameter.return_value.value = 0.05
    sensors.configure_imu(node, mock=True)
    node.create_timer.call_args.args[1]()
    msg = node.create_publisher.return_value.publish.call_args.args[0]
    assert msg.angular_velocity.z == 0.0
