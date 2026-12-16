"""Static validation tests for mmbot_bringup config and world files."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


def test_world_sdf_valid():
    """Verify mmbot_room.sdf parses cleanly and includes required models."""
    pkg_share = get_package_share_directory('mmbot_bringup')
    world_path = os.path.join(pkg_share, 'worlds', 'mmbot_room.sdf')
    assert os.path.isfile(world_path)

    root = ET.parse(world_path).getroot()
    world = root.find('world')
    assert world is not None
    assert world.attrib['name'] == 'mmbot_room'

    models = {m.attrib['name'] for m in world.findall('model')}
    assert {'ground_plane', 'room_walls', 'pickup_table', 'target_box', 'drop_zone'}.issubset(
        models
    )


def test_bridge_and_launch_yaml():
    """Verify bridge YAML and gazebo launch YAML parse and declare required topics."""
    pkg_share = get_package_share_directory('mmbot_bringup')
    bridge_path = os.path.join(pkg_share, 'config', 'bridge', 'ros_gz_bridge.yaml')
    launch_path = os.path.join(pkg_share, 'launch', 'gazebo.launch.yaml')

    with open(bridge_path, 'r', encoding='utf-8') as f:
        bridge_entries = yaml.safe_load(f)
    ros_topics = {entry['ros_topic_name'] for entry in bridge_entries}
    assert {
        '/clock',
        '/scan',
        '/imu/data',
        '/camera/image_raw',
        '/camera/depth/image_raw',
        '/camera/camera_info',
        '/cmd_vel',
        '/odom',
    }.issubset(ros_topics)

    controllers_path = os.path.join(pkg_share, 'config', 'controllers', 'controllers.yaml')
    with open(controllers_path, 'r', encoding='utf-8') as f:
        ctrl = yaml.safe_load(f)
    assert ctrl['arm_controller']['ros__parameters']['joints'] == [
        'arm_base_joint',
        'shoulder_joint',
        'elbow_joint',
        'wrist_joint',
    ]
    assert ctrl['gripper_controller']['ros__parameters']['joints'] == [
        'left_finger_joint',
        'right_finger_joint',
    ]

    with open(launch_path, 'r', encoding='utf-8') as f:
        launch_data = yaml.safe_load(f)
    assert 'launch' in launch_data

    ekf_path = os.path.join(pkg_share, 'config', 'ekf', 'ekf.yaml')
    with open(ekf_path, 'r', encoding='utf-8') as f:
        ekf_cfg = yaml.safe_load(f)['ekf_filter_node']['ros__parameters']
    assert ekf_cfg['odom_frame'] == 'odom'
    assert ekf_cfg['base_link_frame'] == 'base_footprint'
    assert ekf_cfg['publish_tf'] is True

    slam_path = os.path.join(pkg_share, 'config', 'slam', 'mapper_params_online_async.yaml')
    with open(slam_path, 'r', encoding='utf-8') as f:
        slam_cfg = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
    assert slam_cfg['odom_frame'] == 'odom'
    assert slam_cfg['map_frame'] == 'map'
    assert slam_cfg['base_frame'] == 'base_footprint'

    slam_launch_path = os.path.join(pkg_share, 'launch', 'slam.launch.yaml')
    with open(slam_launch_path, 'r', encoding='utf-8') as f:
        assert 'launch' in yaml.safe_load(f)

    nav2_params_path = os.path.join(pkg_share, 'config', 'nav2', 'nav2_params.yaml')
    with open(nav2_params_path, 'r', encoding='utf-8') as f:
        nav2_cfg = yaml.safe_load(f)
    assert nav2_cfg['amcl']['ros__parameters']['base_frame_id'] == 'base_footprint'
    assert nav2_cfg['bt_navigator']['ros__parameters']['robot_base_frame'] == 'base_footprint'

    nav2_launch_path = os.path.join(pkg_share, 'launch', 'nav2.launch.yaml')
    with open(nav2_launch_path, 'r', encoding='utf-8') as f:
        assert 'launch' in yaml.safe_load(f)

    full_demo_path = os.path.join(pkg_share, 'launch', 'full_demo.launch.yaml')
    assert os.path.isfile(full_demo_path)
    with open(full_demo_path, 'r', encoding='utf-8') as f:
        assert 'launch' in yaml.safe_load(f)

    assert os.path.isfile(os.path.join(pkg_share, 'maps', 'mmbot_room.yaml'))
    assert os.path.isfile(os.path.join(pkg_share, 'maps', 'mmbot_room.pgm'))
