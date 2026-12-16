"""Static URDF/Xacro and forward-kinematics reach tests for mmbot_description."""

import math
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


EXPECTED_LINKS = {
    'base_footprint',
    'base_link',
    'front_left_wheel_link',
    'front_right_wheel_link',
    'rear_left_wheel_link',
    'rear_right_wheel_link',
    'mast_link',
    'arm_base_link',
    'upper_arm_link',
    'forearm_link',
    'wrist_link',
    'gripper_base_link',
    'left_finger_link',
    'right_finger_link',
    'grasp_frame',
    'lidar_link',
    'imu_link',
    'camera_link',
    'camera_optical_frame',
}

EXPECTED_ACTUATED_JOINTS = {
    'front_left_wheel_joint',
    'front_right_wheel_joint',
    'rear_left_wheel_joint',
    'rear_right_wheel_joint',
    'arm_base_joint',
    'shoulder_joint',
    'elbow_joint',
    'wrist_joint',
    'left_finger_joint',
    'right_finger_joint',
}


def test_xacro_and_check_urdf():
    """Verify xacro expands cleanly and check_urdf validates the robot model."""
    pkg_share = get_package_share_directory('mmbot_description')
    xacro_path = os.path.join(pkg_share, 'description', 'mmbot.urdf.xacro')
    assert os.path.isfile(xacro_path)

    urdf_xml = subprocess.check_output(['xacro', xacro_path], text=True)
    root = ET.fromstring(urdf_xml)

    links = {elem.attrib['name'] for elem in root.findall('link')}
    joints = {elem.attrib['name'] for elem in root.findall('joint')}
    assert EXPECTED_LINKS.issubset(links)
    assert EXPECTED_ACTUATED_JOINTS.issubset(joints)

    with tempfile.NamedTemporaryFile(suffix='.urdf', mode='w') as tmp:
        tmp.write(urdf_xml)
        tmp.flush()
        result = subprocess.run(
            ['check_urdf', tmp.name],
            capture_output=True,
            text=True,
            check=True,
        )
        assert 'Successfully Parsed XML' in result.stdout

    sim_xml = subprocess.check_output(
        [
            'xacro',
            xacro_path,
            'use_sim:=true',
            'controllers_yaml:=/tmp/controllers.yaml',
        ],
        text=True,
    )
    sim_root = ET.fromstring(sim_xml)
    assert sim_root.find('ros2_control') is not None


def test_arm_reach_check():
    """Prove the 4-DOF arm reaches a target table object in front of base."""
    shoulder_x = -0.04
    shoulder_z = 0.58  # base_link(0.12) + mast_base(0.06) + mast(0.34) + arm_base(0.06)
    l1 = 0.30
    l2 = 0.28
    l3 = 0.13  # wrist(0.06) + grasp_frame(0.07)

    target_x = 0.48  # 0.23 m ahead of front chassis bumper (0.25 m)
    target_z = 0.48  # object center on a 0.45 m table
    wrist_x = target_x - l3
    wrist_z = target_z

    dx = wrist_x - shoulder_x
    dz = wrist_z - shoulder_z
    r = math.hypot(dx, dz)
    assert abs(l1 - l2) <= r <= (l1 + l2)

    cos_elbow = (r * r - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    elbow = math.acos(cos_elbow)
    phi = math.atan2(dx, dz)
    shoulder = phi - math.atan2(l2 * math.sin(elbow), l1 + l2 * math.cos(elbow))
    wrist = (math.pi / 2.0) - (shoulder + elbow)

    # Verify all angles lie within URDF joint limits
    assert -1.5708 <= shoulder <= 2.0944
    assert -2.3562 <= elbow <= 2.3562
    assert -2.0944 <= wrist <= 2.0944

    # Forward kinematics check back to grasp_frame
    fk_x = (
        shoulder_x
        + l1 * math.sin(shoulder)
        + l2 * math.sin(shoulder + elbow)
        + l3 * math.sin(shoulder + elbow + wrist)
    )
    fk_z = (
        shoulder_z
        + l1 * math.cos(shoulder)
        + l2 * math.cos(shoulder + elbow)
        + l3 * math.cos(shoulder + elbow + wrist)
    )
    assert math.isclose(fk_x, target_x, abs_tol=1e-6)
    assert math.isclose(fk_z, target_z, abs_tol=1e-6)
