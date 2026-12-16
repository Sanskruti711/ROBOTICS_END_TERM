#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ros2_ws/install/setup.bash"
set -u

mkdir -p "${REPO_ROOT}/docs/test_logs"
rm -f /dev/shm/fastrtps_* 2>/dev/null || true
ros2 daemon stop >/dev/null 2>&1 || true
ros2 daemon start >/dev/null 2>&1 || true

WORLD_PATH="$(ros2 pkg prefix mmbot_bringup)/share/mmbot_bringup/worlds/mmbot_room.sdf"
LOG_GZ="${REPO_ROOT}/docs/test_logs/CP8_gazebo.log"
LOG_MG="${REPO_ROOT}/docs/test_logs/CP8_move_group.log"
LOG_PP="${REPO_ROOT}/docs/test_logs/CP8_pick_place.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP8_runtime.log"

cleanup() {
  pkill -TERM -P "${GZ_PID:-0}" 2>/dev/null || true
  pkill -TERM -P "${MG_PID:-0}" 2>/dev/null || true
  pkill -TERM -P "${DET_PID:-0}" 2>/dev/null || true
  pkill -TERM -P "${PP_PID:-0}" 2>/dev/null || true
  pkill -TERM -f "gz sim -s" 2>/dev/null || true
  pkill -TERM -f "move_group" 2>/dev/null || true
  pkill -TERM -f "object_detector" 2>/dev/null || true
  pkill -TERM -f "pick_place" 2>/dev/null || true
  pkill -TERM -f "ekf_node" 2>/dev/null || true
  pkill -TERM -f "parameter_bridge" 2>/dev/null || true
  pkill -TERM -f "robot_state_publisher" 2>/dev/null || true
  sleep 2
  pkill -KILL -f "gz sim -s" 2>/dev/null || true
}
trap cleanup EXIT

export LIBGL_ALWAYS_SOFTWARE=1

ros2 launch mmbot_bringup gazebo.launch.yaml \
  "gz_args:=-s -r --headless-rendering ${WORLD_PATH}" \
  > "${LOG_GZ}" 2>&1 &
GZ_PID=$!

sleep 6

ros2 launch mmbot_moveit_config move_group.launch.yaml \
  > "${LOG_MG}" 2>&1 &
MG_PID=$!

ros2 launch mmbot_mission object_detector.launch.yaml \
  > /dev/null 2>&1 &
DET_PID=$!

ros2 launch mmbot_mission pick_place.launch.yaml \
  > "${LOG_PP}" 2>&1 &
PP_PID=$!

python3 -u -c "
import re
import subprocess
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, Twist
from moveit_msgs.action import MoveGroup
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
import tf2_ros

rclpy.init()
node = Node('cp8_verifier')
latest_det = None
latest_js = None
node.create_subscription(PoseStamped, '/detected_object', lambda m: globals().__setitem__('latest_det', m), 10)
node.create_subscription(JointState, '/joint_states', lambda m: globals().__setitem__('latest_js', m), 10)
tf_buf = tf2_ros.Buffer()
tf_listener = tf2_ros.TransformListener(tf_buf, node)
cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
pick_cli = node.create_client(Trigger, '/pick_object')
place_cli = node.create_client(Trigger, '/place_object')
mg_ac = ActionClient(node, MoveGroup, '/move_action')
arm_ac = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
grip_ac = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')

t0 = time.monotonic()
while (
    latest_det is None
    or not pick_cli.service_is_ready()
    or not place_cli.service_is_ready()
    or not mg_ac.server_is_ready()
    or not arm_ac.server_is_ready()
    or not grip_ac.server_is_ready()
) and time.monotonic() - t0 < 150.0:
    rclpy.spin_once(node, timeout_sec=0.2)
assert latest_det is not None, 'No /detected_object'
assert pick_cli.service_is_ready() and place_cli.service_is_ready(), 'pick_place services not ready'
assert mg_ac.server_is_ready() and arm_ac.server_is_ready() and grip_ac.server_is_ready(), 'MoveIt/controllers not ready'
time.sleep(2.0)
print(f'CP8 stack ready in {time.monotonic() - t0:.1f}s')

# Approach pickup table using /detected_object distance until target x <= 0.52m in base_link
t_app = time.monotonic()
while latest_det.pose.position.x > 0.52 and time.monotonic() - t_app < 35.0:
    tw = Twist()
    tw.linear.x = 0.22 if latest_det.pose.position.x > 0.75 else 0.10
    cmd_pub.publish(tw)
    rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.05)
cmd_pub.publish(Twist())
for _ in range(15):
    rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.05)
print(f'Approached object at base_link=({latest_det.pose.position.x:.3f}, {latest_det.pose.position.y:.3f}, {latest_det.pose.position.z:.3f})')

def get_target_z():
    out = subprocess.check_output(
        ['gz', 'topic', '-e', '-t', '/world/mmbot_room/pose/info', '-n', '1'],
        text=True,
        timeout=10,
    )
    for blk in out.split('pose {')[1:]:
        if 'name: \"target_box\"' in blk:
            pos_m = re.search(r'position\s*\{([^}]*)\}', blk)
            if not pos_m:
                return 0.0, 0.0, 0.0
            body = pos_m.group(1)
            x_m = re.search(r'x:\s*([-+0-9.eE]+)', body)
            y_m = re.search(r'y:\s*([-+0-9.eE]+)', body)
            z_m = re.search(r'z:\s*([-+0-9.eE]+)', body)
            return (
                float(x_m.group(1)) if x_m else 0.0,
                float(y_m.group(1)) if y_m else 0.0,
                float(z_m.group(1)) if z_m else 0.0,
            )
    raise RuntimeError('target_box not found in gz pose/info')

p0 = get_target_z()
print(f'Initial target_box gz pose=({p0[0]:.3f}, {p0[1]:.3f}, {p0[2]:.3f})')

# Call /pick_object
fut = pick_cli.call_async(Trigger.Request())
while not fut.done():
    rclpy.spin_once(node, timeout_sec=0.1)
res = fut.result()
print(f'pick_object: success={res.success}, message={res.message}')
if latest_js is not None:
    pos_js = dict(zip(latest_js.name, latest_js.position))
    print(f'post-pick joints: arm={[round(pos_js.get(j, 0.0), 3) for j in [\"arm_base_joint\", \"shoulder_joint\", \"elbow_joint\", \"wrist_joint\", \"left_finger_joint\", \"right_finger_joint\"]]}')
if tf_buf.can_transform('base_footprint', 'grasp_frame', rclpy.time.Time()):
    gf = tf_buf.lookup_transform('base_footprint', 'grasp_frame', rclpy.time.Time()).transform.translation
    print(f'post-pick grasp_frame in base_footprint=({gf.x:.3f}, {gf.y:.3f}, {gf.z:.3f})')
assert res.success, f'pick_object failed: {res.message}'

p_lift1 = get_target_z()
time.sleep(3.0)
p_lift2 = get_target_z()
print(f'Lifted target_box gz pose t+0s=({p_lift1[0]:.3f}, {p_lift1[1]:.3f}, {p_lift1[2]:.3f}), t+3s=({p_lift2[0]:.3f}, {p_lift2[1]:.3f}, {p_lift2[2]:.3f})')
assert p_lift1[2] > p0[2] + 0.08, f'Object not lifted enough: {p_lift1[2]:.3f}'
assert p_lift2[2] > p0[2] + 0.08, f'Object dropped during hold: {p_lift2[2]:.3f}'

# Call /place_object
fut2 = place_cli.call_async(Trigger.Request())
while not fut2.done():
    rclpy.spin_once(node, timeout_sec=0.1)
res2 = fut2.result()
print(f'place_object: success={res2.success}, message={res2.message}')
assert res2.success, f'place_object failed: {res2.message}'

time.sleep(1.5)
p_end = get_target_z()
print(f'Placed target_box gz pose=({p_end[0]:.3f}, {p_end[1]:.3f}, {p_end[2]:.3f})')
assert 0.45 <= p_end[2] <= 0.53, f'Placed object z out of expected tabletop range: {p_end[2]:.3f}'

node.destroy_node()
rclpy.shutdown()
print('CP8_PICK_LIFT_HOLD_PLACE_PASSED')
" > "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
