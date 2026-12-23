"""Verify the debug overlay at both camera resolutions."""

from autonomous_nav.lane_debug import annotate, Settings
import numpy as np
import pytest


@pytest.mark.parametrize('width', [320, 640])
@pytest.mark.parametrize('shift', [-40, 0, 40])
def test_center(width, shift):
    image = np.full((width * 3 // 4, width, 3), 240, np.uint8)
    for x in [width // 4 + shift, 3 * width // 4 + shift]:
        image[:, x - 8:x + 9] = 0
    assert annotate(image, Settings()) == shift


@pytest.mark.parametrize('positions', [[], [80], [120, 180], [60, 120, 240]])
def test_no_valid_pair(positions):
    image = np.full((240, 320, 3), 240, np.uint8)
    for x in positions:
        image[:, x - 8:x + 9] = 0
    assert annotate(image, Settings()) is None
