"""Static validation tests for mmbot_moveit_config."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


def test_srdf_and_controllers():
    """Verify SRDF groups/states and MoveIt controller joint names match."""
    pkg_share = get_package_share_directory('mmbot_moveit_config')
    srdf_path = os.path.join(pkg_share, 'config', 'mmbot.srdf')
    assert os.path.isfile(srdf_path)

    root = ET.parse(srdf_path).getroot()
    groups = {g.attrib['name'] for g in root.findall('group')}
    assert {'arm', 'gripper'}.issubset(groups)

    states = {s.attrib['name'] for s in root.findall('group_state')}
    assert {'home', 'pre_grasp', 'grasp', 'lift', 'open', 'closed'}.issubset(states)

    ctrl_path = os.path.join(pkg_share, 'config', 'moveit_controllers.yaml')
    with open(ctrl_path, 'r', encoding='utf-8') as f:
        ctrl = yaml.safe_load(f)['move_group']['ros__parameters'][
            'moveit_simple_controller_manager'
        ]
    assert ctrl['arm_controller']['joints'] == [
        'arm_base_joint',
        'shoulder_joint',
        'elbow_joint',
        'wrist_joint',
    ]
    assert ctrl['gripper_controller']['joints'] == [
        'left_finger_joint',
        'right_finger_joint',
    ]


def test_moveit_yaml_configs():
    """Verify kinematics, joint_limits, ompl, and launch YAML parse cleanly."""
    pkg_share = get_package_share_directory('mmbot_moveit_config')
    for rel in (
        'config/kinematics.yaml',
        'config/joint_limits.yaml',
        'config/ompl_planning.yaml',
        'launch/move_group.launch.yaml',
    ):
        path = os.path.join(pkg_share, rel)
        assert os.path.isfile(path)
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
        assert data is not None
