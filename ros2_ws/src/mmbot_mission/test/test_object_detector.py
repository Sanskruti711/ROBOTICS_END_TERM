"""Unit tests for HSV segmentation and depth deprojection in object_detector."""

import math

from mmbot_mission.object_detector import detect_red_object
import numpy as np


def test_detect_red_object_deprojection():
    """Verify synthetic red box is detected and deprojected accurately."""
    width, height = 640, 480
    fx = fy = 554.25
    cx, cy = 320.0, 240.0

    bgr = np.full((height, width, 3), 120, dtype=np.uint8)
    depth = np.full((height, width), 2.5, dtype=np.float32)

    # Paint a 40x40 red rectangle centered at (u=360, v=220) at depth 1.20 m
    u0, u1 = 340, 380
    v0, v1 = 200, 240
    bgr[v0:v1, u0:u1] = (10, 10, 230)
    depth[v0:v1, u0:u1] = 1.20

    result = detect_red_object(bgr, depth, fx, fy, cx, cy, object_half_depth=0.025)
    assert result is not None
    x_opt, y_opt, z_opt = result

    expected_z = 1.225
    expected_x = (359.5 - cx) * expected_z / fx
    expected_y = (219.5 - cy) * expected_z / fy
    assert math.isclose(z_opt, expected_z, abs_tol=1e-4)
    assert math.isclose(x_opt, expected_x, abs_tol=5e-3)
    assert math.isclose(y_opt, expected_y, abs_tol=5e-3)


def test_detect_red_object_none_when_absent():
    """Verify detector returns None when no red target exists in frame."""
    bgr = np.full((240, 320, 3), 100, dtype=np.uint8)
    depth = np.full((240, 320), 1.5, dtype=np.float32)
    assert detect_red_object(bgr, depth, 500.0, 500.0, 160.0, 120.0) is None
