import sys
from unittest.mock import MagicMock

from autonomous_bringup import sensors
import pytest


def test_sensor_messages(monkeypatch):
    node = MagicMock()
    params = {'trigger_echo_bcm': [4, 5, 6, 7, 10, 11], 'gyro_z_bias': 0.1,
              'ultrasonic_bias_mm': 80}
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
    gpiozero.DistanceSensor.return_value.distance = 0.165
    sensors.configure_imu(node)
    sensors.configure_tof(node)
    sensors.configure_sonar(node)
    for timer in node.create_timer.call_args_list:
        timer.args[1]()
    messages = [call.args[0] for call in node.create_publisher.return_value.publish.call_args_list]
    assert messages[0].angular_velocity.z == pytest.approx(0.2)
    assert [msg.range for msg in messages[1:]] == pytest.approx([0.5, 0.085, 0.085, 0.085])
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
