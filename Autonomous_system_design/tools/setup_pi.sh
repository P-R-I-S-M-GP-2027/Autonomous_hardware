#!/usr/bin/env bash
# Run as the Pi login user on Ubuntu with ROS 2 Jazzy already installed.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/jazzy/setup.bash || $(uname -m) != aarch64 || $EUID == 0 ]]; then
    echo "Use a non-root account on the 64-bit Pi with ROS Jazzy installed." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3-dev python3-venv python3-pip \
    python3-colcon-common-extensions python3-rosdep python3-lgpio python3-gpiozero \
    python3-smbus i2c-tools libi2c-dev libgpiod-dev v4l-utils ros-jazzy-v4l2-camera \
    ros-jazzy-compressed-image-transport
if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
venv="$HOME/.venvs/autonomous-jazzy"
/usr/bin/python3 -m venv --system-site-packages "$venv"
source "$venv/bin/activate"
wheels=()
if [[ -d install/pi-downloads ]]; then
    wheels=(--find-links install/pi-downloads)
fi
python3 -m pip install "${wheels[@]}" -r src/autonomous_bringup/requirements.txt
python3 -c 'import rclpy, gpiozero, lgpio, board, adafruit_mpu6050, adafruit_vl53l0x'
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
python3 /usr/bin/colcon build --base-paths src --build-base build/pi \
    --install-base install/pi --executor sequential --symlink-install
source install/pi/setup.bash
python3 /usr/bin/colcon test --base-paths src --build-base build/pi \
    --install-base install/pi --executor sequential
python3 /usr/bin/colcon test-result --test-result-base build/pi --verbose
# The laptop owns the camera in this deployment.
for device in /dev/i2c-1 /dev/gpiochip0; do
    if [[ ! -r $device || ! -w $device ]]; then
        echo "Check device availability and user access for $device" >&2
    fi
done
echo 'Setup and simulated tests complete. Physical robot has not been launched.'
