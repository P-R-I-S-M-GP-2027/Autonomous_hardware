import math
import sys
from unittest.mock import MagicMock, PropertyMock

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

    class FakeSensor:
        def __init__(self, **kwargs):
            self.max_distance = kwargs['max_distance']
            self._read()

        def _read(self):
            return 0.165 / self.max_distance

    gpiozero.DistanceSensor = FakeSensor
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


@pytest.mark.parametrize('code', [5, 121])
def test_imu_retry(code):
    sensor = MagicMock()
    gyro = PropertyMock(side_effect=[OSError(code, 'bus'), (1, 2, 3)])
    type(sensor).gyro = gyro
    sensor.acceleration = (0, 0, 9.8)
    assert sensors.read_imu(sensor) == ((1, 2, 3), sensor.acceleration)
    assert gyro.call_count == 2
    gyro.side_effect = OSError(code, 'bus')
    with pytest.raises(OSError):
        sensors.read_imu(sensor)
    assert gyro.call_count == 4


def test_missing_echo_does_not_block_or_republish(monkeypatch):
    node = MagicMock()
    node.get_clock().now().to_msg.return_value = sensors.Range().header.stamp
    node.declare_parameter.side_effect = lambda key, default: MagicMock(
        value=[17, 27, 22, 23, 24, 25] if key == 'trigger_echo_bcm' else default)
    devices = [MagicMock(latest=[]) for _ in range(3)]
    monkeypatch.setattr(sensors, 'make_sonar', MagicMock(side_effect=devices))
    sensors.configure_sonar(node)
    now = sensors.time.monotonic()
    devices[1].latest.append((now, 0.4))
    devices[2].latest.append((now, None))
    for timer in node.create_timer.call_args_list:
        timer.args[1]()
        timer.args[1]()
    publish = node.create_publisher.return_value.publish
    assert publish.call_count == 2
    assert publish.call_args_list[0].args[0].range == pytest.approx(0.4)
    assert math.isnan(publish.call_args.args[0].range)
    devices[1].latest.append((now - 1, 0.8))
    node.create_timer.call_args_list[1].args[1]()
    assert math.isnan(publish.call_args.args[0].range)


def test_tof_invalid_then_recovers(monkeypatch):
    node = MagicMock()
    node.get_clock().now().to_msg.return_value = sensors.Range().header.stamp
    node.declare_parameter.return_value.value = 80
    module = MagicMock()
    monkeypatch.setitem(sys.modules, 'board', MagicMock())
    monkeypatch.setitem(sys.modules, 'adafruit_vl53l0x', module)
    sensors.configure_tof(node)
    read = node.create_timer.call_args.args[1]
    publish = node.create_publisher.return_value.publish
    module.VL53L0X.return_value.range = 8190
    read()
    assert math.isnan(publish.call_args.args[0].range)
    module.VL53L0X.return_value.range = 580
    read()
    assert publish.call_args.args[0].range == pytest.approx(0.5)


def test_gpio_workers_with_silent_left_channel(monkeypatch):
    gpiozero = pytest.importorskip('gpiozero')
    from gpiozero.pins.mock import MockFactory, MockTriggerPin

    factory = MockFactory()
    monkeypatch.setattr(gpiozero.Device, 'pin_factory', factory)
    for trigger, echo in [(22, 23), (24, 25)]:
        factory.pin(trigger, pin_class=MockTriggerPin, echo_pin=factory.pin(echo),
                    echo_time=0.003)
    devices = [sensors.make_sonar(t, e) for t, e in [(17, 27), (22, 23), (24, 25)]]
    try:
        deadline = sensors.time.monotonic() + 3.0
        while sensors.time.monotonic() < deadline:
            if all(device.latest for device in devices):
                break
            sensors.time.sleep(0.02)
        assert devices[0].latest[-1][1] is None
        assert all(device.latest[-1][1] > 0 for device in devices[1:])
    finally:
        for device in devices:
            device.close()
