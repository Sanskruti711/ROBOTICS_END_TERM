"""Unit tests for the mission_manager state machine and launch config."""

import os

from ament_index_python.packages import get_package_share_directory
from mmbot_mission.mission_manager import MissionCoordinator, MissionState
import yaml


def test_mission_nominal_sequence_and_start_pose():
    """Verify full INIT -> SEARCH -> APPROACH -> PICK -> TRANSPORT -> PLACE -> RETURN -> DONE."""
    mc = MissionCoordinator(max_retries=2)
    returned_pose = []

    def handle_init():
        mc.set_start_pose(0.1, -0.05, 0.02)
        return True

    def handle_return():
        returned_pose.append(mc.start_pose)
        return True

    handlers = {
        MissionState.INIT: handle_init,
        MissionState.SEARCH: lambda: True,
        MissionState.APPROACH: lambda: True,
        MissionState.PICK: lambda: True,
        MissionState.TRANSPORT: lambda: True,
        MissionState.PLACE: lambda: True,
        MissionState.RETURN: handle_return,
    }

    while mc.state not in (MissionState.DONE, MissionState.FAILED):
        mc.step(handlers)

    assert mc.state == MissionState.DONE
    assert mc.history == [
        MissionState.INIT,
        MissionState.SEARCH,
        MissionState.APPROACH,
        MissionState.PICK,
        MissionState.TRANSPORT,
        MissionState.PLACE,
        MissionState.RETURN,
        MissionState.DONE,
    ]
    assert returned_pose == [(0.1, -0.05, 0.02)]


def test_mission_retry_and_failure():
    """Verify transient failures retry cleanly and exhausted retries enter FAILED."""
    mc = MissionCoordinator(max_retries=2)
    pick_attempts = [0]

    def flaky_pick():
        pick_attempts[0] += 1
        return pick_attempts[0] >= 2

    handlers = {
        MissionState.INIT: lambda: True,
        MissionState.SEARCH: lambda: True,
        MissionState.APPROACH: lambda: True,
        MissionState.PICK: flaky_pick,
        MissionState.TRANSPORT: lambda: True,
        MissionState.PLACE: lambda: False,
        MissionState.RETURN: lambda: True,
    }

    while mc.state not in (MissionState.DONE, MissionState.FAILED):
        mc.step(handlers)

    assert pick_attempts[0] == 2
    assert mc.state == MissionState.FAILED


def test_mission_launch_yaml():
    """Verify mission.launch.yaml parses cleanly."""
    pkg_share = get_package_share_directory('mmbot_mission')
    path = os.path.join(pkg_share, 'launch', 'mission.launch.yaml')
    assert os.path.isfile(path)
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    assert 'launch' in data
