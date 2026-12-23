#!/usr/bin/env bash
# Run on the Pi with both ROS camera launches stopped.
set -eu
device=${1:-/dev/video0}
v4l2-ctl --list-devices
if [[ ! -c "$device" ]]; then
    echo "$device is missing. Check the USB connection and device list above."
    exit 1
fi
if fuser -v "$device"; then
    echo "Stop the process using $device before testing."
    exit 1
fi
v4l2-ctl -d "$device" --list-formats-ext
capture=$(mktemp)
trap 'rm -f "$capture"' EXIT
for format in YUYV MJPG; do
    echo "Testing $format at 320x240, 15 fps"
    : > "$capture"
    if timeout -k 2s 10s v4l2-ctl -d "$device" \
        --set-fmt-video="width=320,height=240,pixelformat=$format" \
        --set-parm=15 --get-fmt-video --get-parm \
        --stream-mmap=4 --stream-count=30 --stream-to="$capture" &&
        [[ -s "$capture" ]]; then
        echo "$format capture completed ($(wc -c < "$capture") bytes)."
        if [[ "$format" == YUYV ]]; then
            echo "Check the reported format and rate, then test the ROS camera launch alone."
            exit 0
        fi
        echo "Only the MJPG test succeeded. The ROS launch requests YUYV."
        exit 2
    fi
    echo "$format failed or timed out ($(wc -c < "$capture") bytes)."
done
echo "Both capture tests failed. Check recent USB and uvcvideo kernel messages."
exit 1
