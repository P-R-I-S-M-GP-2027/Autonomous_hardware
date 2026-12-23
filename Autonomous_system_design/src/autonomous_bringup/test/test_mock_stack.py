"""Exercise the installed launch file and its nodes in a separate ROS process."""

from pathlib import Path
import subprocess
import sys


def test_mock_stack():
    script = Path(__file__).resolve().parents[3] / 'tools' / 'check_mock_stack.py'
    subprocess.run([sys.executable, str(script)], check=True)


def test_lane_pipeline():
    script = Path(__file__).resolve().parents[3] / 'tools' / 'check_lane_pipeline.py'
    subprocess.run([sys.executable, str(script)], check=True)
