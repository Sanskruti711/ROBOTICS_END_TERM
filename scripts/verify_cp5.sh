#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ros2_ws/install/setup.bash"
set -u

mkdir -p "${REPO_ROOT}/docs/test_logs"
ros2 daemon start >/dev/null 2>&1 || true

WORLD_PATH="$(ros2 pkg prefix mmbot_bringup)/share/mmbot_bringup/worlds/mmbot_room.sdf"
LOG_LAUNCH="${REPO_ROOT}/docs/test_logs/CP5_launch.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP5_runtime.log"

cleanup() {
  pkill -TERM -P "${LPID:-0}" 2>/dev/null || true
  pkill -TERM -f "gz sim -s" 2>/dev/null || true
  pkill -TERM -f "nav2" 2>/dev/null || true
  pkill -TERM -f "ekf_node" 2>/dev/null || true
  pkill -TERM -f "parameter_bridge" 2>/dev/null || true
  pkill -TERM -f "robot_state_publisher" 2>/dev/null || true
  sleep 2
  pkill -KILL -f "gz sim -s" 2>/dev/null || true
}
trap cleanup EXIT

export LIBGL_ALWAYS_SOFTWARE=1

ros2 launch mmbot_bringup nav2.launch.yaml \
  "gz_args:=-s -r --headless-rendering ${WORLD_PATH}" \
  > "${LOG_LAUNCH}" 2>&1 &
LPID=$!

python3 -u -c "
import math
import subprocess
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
import tf2_ros

rclpy.init()
node = Node('cp5_nav2_tester')
client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
nav_active_cli = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
loc_active_cli = node.create_client(Trigger, '/lifecycle_manager_localization/is_active')
buf = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buf, node)

def is_active(cli):
    if not cli.service_is_ready():
        return False
    fut = cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
    return fut.done() and fut.result() is not None and fut.result().success

# Wait for Nav2 lifecycle managers, action server, and map->base_footprint TF
t0 = time.monotonic()
while time.monotonic() - t0 < 180.0:
    rclpy.spin_once(node, timeout_sec=0.3)
    if (
        client.server_is_ready()
        and buf.can_transform('map', 'base_footprint', rclpy.time.Time())
        and is_active(loc_active_cli)
        and is_active(nav_active_cli)
    ):
        print(f'Nav2 active and ready in {time.monotonic() - t0:.1f}s')
        break
else:
    raise SystemExit('Timeout waiting for Nav2 active / TF')

def get_pose():
    tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    return tf.transform.translation.x, tf.transform.translation.y

def send_goal(x, y, yaw, label, track_obs=None):
    goal = NavigateToPose.Goal()
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    goal.pose = pose

    print(f'Sending {label}: ({x:.2f}, {y:.2f}, yaw={yaw:.2f})')
    send_fut = client.send_goal_async(goal)
    while not send_fut.done():
        rclpy.spin_once(node, timeout_sec=0.1)
    gh = send_fut.result()
    assert gh.accepted, f'{label} rejected'

    res_fut = gh.get_result_async()
    min_obs_dist = 999.0
    t_start = time.monotonic()
    while not res_fut.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if track_obs is not None:
            px, py = get_pose()
            d = math.hypot(px - track_obs[0], py - track_obs[1])
            if d < min_obs_dist:
                min_obs_dist = d
        if time.monotonic() - t_start > 180.0:
            raise SystemExit(f'{label} timed out after 180s')

    res = res_fut.result()
    px, py = get_pose()
    err = math.hypot(px - x, py - y)
    print(f'{label} status={res.status}, final_pose=({px:.3f}, {py:.3f}), err={err:.3f}m')
    assert res.status == GoalStatus.STATUS_SUCCEEDED, f'{label} failed with status {res.status}'
    assert err < 0.30, f'{label} pose error too large: {err:.3f}m'
    if track_obs is not None:
        print(f'{label} min_dist_to_added_obstacle={min_obs_dist:.3f}m')
        assert min_obs_dist > 0.35, f'Robot passed too close to obstacle: {min_obs_dist:.3f}m'

send_goal(1.45, 0.0, 0.0, 'Goal_1_Pickup_Front')

node.destroy_node()
rclpy.shutdown()
print('SINGLE_GOAL_NAV2_VERIFICATION_SUCCEEDED')
" > "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
