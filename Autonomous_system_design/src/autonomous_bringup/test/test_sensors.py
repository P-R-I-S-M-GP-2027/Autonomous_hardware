import math
from pathlib import Path
import sys
from unittest.mock import MagicMock

from autonomous_bringup import sensors
import pytest
import yaml


def test_sensor_messages(monkeypatch):
    node = MagicMock()
    params = {'trigger_echo_bcm': [4, 5, 6, 7, 10, 11], 'gyro_z_bias': 0.1,
              'ultrasonic_bias_m': 0.01, 'tof_bias_mm': 80}
    node.declare_parameter.side_effect = lambda key, default: MagicMock(
        value=params.get(key, default))
    node.get_clock().now().to_msg.return_value = sensors.Imu().header.stamp
    for module in ('board', 'adafruit_mpu6050', 'adafruit_vl53l0x', 'gpiozero'):
        monkeypatch.setitem(sys.modules, module, MagicMock())

    import adafruit_mpu6050
    import adafruit_vl53l0x
    import gpiozero

    imu = adafruit_mpu6050.MPU6050.return_value
    imu.gyro = (0.0, 0.0, 0.3)
    imu.acceleration = (0.0, 0.0, 9.8)
    adafruit_vl53l0x.VL53L0X.return_value.range = 580
    gpiozero.DistanceSensor.return_value.distance = 0.7
    sensors.configure_imu(node)
    sensors.configure_tof(node)
    sensors.configure_sonar(node)
    for timer in node.create_timer.call_args_list:
        timer.args[1]()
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
    assert config['mpu6050']['ros__parameters']['gyro_z_bias'] == pytest.approx(
        math.radians(3.0), abs=1e-5)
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
