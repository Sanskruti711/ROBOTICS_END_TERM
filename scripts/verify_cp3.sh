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
LOG_LAUNCH="${REPO_ROOT}/docs/test_logs/CP3_launch.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP3_runtime.log"

cleanup() {
  pkill -TERM -P "${LPID:-0}" 2>/dev/null || true
  pkill -TERM -f "gz sim -s" 2>/dev/null || true
  pkill -TERM -f "parameter_bridge" 2>/dev/null || true
  pkill -TERM -f "robot_state_publisher" 2>/dev/null || true
  sleep 2
  pkill -KILL -f "gz sim -s" 2>/dev/null || true
}
trap cleanup EXIT

export LIBGL_ALWAYS_SOFTWARE=1

ros2 launch mmbot_bringup gazebo.launch.yaml \
  "gz_args:=-s -r --headless-rendering ${WORLD_PATH}" \
  > "${LOG_LAUNCH}" 2>&1 &
LPID=$!

# Wait until all 3 ros2_control controllers are active
for _ in $(seq 1 45); do
  CTRL_OUT="$(ros2 control list_controllers 2>/dev/null || true)"
  if echo "${CTRL_OUT}" | grep -q "joint_state_broadcaster.*active" && \
     echo "${CTRL_OUT}" | grep -q "arm_controller.*active" && \
     echo "${CTRL_OUT}" | grep -q "gripper_controller.*active"; then
    break
  fi
  sleep 1
done

{
  echo "=== CONTROLLERS ==="
  ros2 control list_controllers
  echo "=== DIFF_DRIVE_ODOM_TEST ==="
  python3 -u -c "
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

rclpy.init()
node = Node('cp3_drive_tester')
odom_msgs = []
node.create_subscription(Odometry, '/odom', lambda m: odom_msgs.append(m), 10)
pub = node.create_publisher(Twist, '/cmd_vel', 10)

t0 = time.monotonic()
while not odom_msgs and time.monotonic() - t0 < 10.0:
    rclpy.spin_once(node, timeout_sec=0.1)
assert odom_msgs, 'No /odom received'
x0 = odom_msgs[-1].pose.pose.position.x
y0 = odom_msgs[-1].pose.pose.position.y
print(f'initial_odom=({x0:.3f}, {y0:.3f})')

cmd = Twist()
cmd.linear.x = 0.25
t_drive = time.monotonic()
while time.monotonic() - t_drive < 4.0:
    pub.publish(cmd)
    rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.05)

pub.publish(Twist())
for _ in range(10):
    rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.05)

x1 = odom_msgs[-1].pose.pose.position.x
y1 = odom_msgs[-1].pose.pose.position.y
dx = math.hypot(x1 - x0, y1 - y0)
print(f'final_odom=({x1:.3f}, {y1:.3f}), displacement={dx:.3f} m')
node.destroy_node()
rclpy.shutdown()
assert dx > 0.15, f'Expected displacement > 0.15 m, got {dx:.3f}'
"
  echo "=== ARM_TRAJECTORY_TEST ==="
  ros2 action send_goal /arm_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['arm_base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint'], points: [{positions: [0.3, 0.8, 1.1, -0.5], time_from_start: {sec: 2, nanosec: 0}}]}}"
  echo "=== GRIPPER_OPEN_TEST ==="
  ros2 action send_goal /gripper_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['left_finger_joint', 'right_finger_joint'], points: [{positions: [0.04, 0.04], time_from_start: {sec: 1, nanosec: 0}}]}}"
  echo "=== GRIPPER_CLOSE_TEST ==="
  ros2 action send_goal /gripper_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['left_finger_joint', 'right_finger_joint'], points: [{positions: [0.005, 0.005], time_from_start: {sec: 1, nanosec: 0}}]}}"
  echo "=== JOINT_STATES_CHECK ==="
  python3 -u -c "
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

rclpy.init()
node = Node('cp3_joint_checker')
latest = None
def cb(msg):
    global latest
    latest = msg
node.create_subscription(JointState, '/joint_states', cb, 10)
t0 = time.monotonic()
while latest is None and time.monotonic() - t0 < 8.0:
    rclpy.spin_once(node, timeout_sec=0.1)
assert latest is not None, 'No /joint_states received'
pos = dict(zip(latest.name, latest.position))
for j in ['arm_base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint', 'left_finger_joint', 'right_finger_joint']:
    print(f'{j}={pos.get(j):.4f}')
node.destroy_node()
rclpy.shutdown()
assert abs(pos['arm_base_joint'] - 0.3) < 0.08
assert abs(pos['shoulder_joint'] - 0.8) < 0.08
assert abs(pos['elbow_joint'] - 1.1) < 0.08
assert abs(pos['wrist_joint'] - (-0.5)) < 0.08
assert abs(pos['left_finger_joint'] - 0.005) < 0.008
assert abs(pos['right_finger_joint'] - 0.005) < 0.008
"
} > "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
