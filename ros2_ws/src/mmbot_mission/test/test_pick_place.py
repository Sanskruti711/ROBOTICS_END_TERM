"""Unit tests for 4-DOF analytical IK in pick_place."""

import math

from mmbot_mission.pick_place import (
    compute_arm_ik,
    L1,
    L2,
    L3,
    SHOULDER_X,
    SHOULDER_Z,
)
import pytest


def test_compute_arm_ik_reaches_table_object():
    """Verify IK solution reproduces target grasp_frame pose via FK."""
    tx, ty, tz = 0.48, 0.04, 0.36
    yaw, shoulder, elbow, wrist = compute_arm_ik(tx, ty, tz)

    assert math.isclose(yaw, math.atan2(ty, tx - SHOULDER_X), abs_tol=1e-6)
    rho = (
        L1 * math.sin(shoulder)
        + L2 * math.sin(shoulder + elbow)
        + L3 * math.sin(shoulder + elbow + wrist)
    )
    fk_x = SHOULDER_X + rho * math.cos(yaw)
    fk_y = rho * math.sin(yaw)
    fk_z = (
        SHOULDER_Z
        + L1 * math.cos(shoulder)
        + L2 * math.cos(shoulder + elbow)
        + L3 * math.cos(shoulder + elbow + wrist)
    )
    assert math.isclose(fk_x, tx, abs_tol=1e-5)
    assert math.isclose(fk_y, ty, abs_tol=1e-5)
    assert math.isclose(fk_z, tz, abs_tol=1e-5)


def test_compute_arm_ik_out_of_reach_raises():
    """Verify unreachable coordinates raise ValueError."""
    with pytest.raises(ValueError):
        compute_arm_ik(2.0, 0.0, 0.36)
