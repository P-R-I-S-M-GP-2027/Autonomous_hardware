# Source from Bash on the Pi. Use the system Python ROS executables with
# the sensor libraries from the same Python version's virtual environment.
robot_workspace=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash || return 1
source "$robot_workspace/install/setup.bash" || return 1
sensor_site=$("$HOME/robot_venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))') || return 1
export PYTHONPATH="$sensor_site${PYTHONPATH:+:$PYTHONPATH}"
unset sensor_site robot_workspace
/usr/bin/python3 -c 'import adafruit_mpu6050, adafruit_vl53l0x, board, gpiozero; print("Sensor imports OK")'
