#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ros2_ws/install/setup.bash"
set -u

mkdir -p "${REPO_ROOT}/docs/test_logs"

# Warm up ROS 2 daemon so CLI discovery is fast
ros2 daemon start >/dev/null 2>&1 || true

xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 timeout 45s \
  ros2 launch mmbot_description display.launch.yaml \
  > "${REPO_ROOT}/docs/test_logs/CP1_launch.log" 2>&1 &
LPID=$!

# Wait until robot_state_publisher, joint_state_publisher_gui, and rviz2 are active
for _ in $(seq 1 25); do
  NODES="$(ros2 node list 2>/dev/null || true)"
  if echo "${NODES}" | grep -q "/robot_state_publisher" && \
     echo "${NODES}" | grep -q "/joint_state_publisher_gui" && \
     echo "${NODES}" | grep -q "/rviz2"; then
    break
  fi
  sleep 1
done

sleep 2

{
  echo "=== NODES ==="
  ros2 node list
  echo "=== TOPICS ==="
  ros2 topic list
  echo "=== JOINT_STATES ==="
  timeout 10s ros2 topic echo /joint_states --once
  echo "=== VIEW_FRAMES ==="
  ros2 run tf2_tools view_frames -o "${REPO_ROOT}/docs/test_logs/CP1_frames"
  echo "=== TF_ECHO_ZERO ==="
  timeout 5s ros2 run tf2_ros tf2_echo base_footprint grasp_frame || true
} > "${REPO_ROOT}/docs/test_logs/CP1_runtime.log" 2>&1

# Cleanly terminate launch processes before the moved-joint TF test
pkill -TERM -P "${LPID}" 2>/dev/null || true
pkill -TERM -f "joint_state_publisher_gui" 2>/dev/null || true
pkill -TERM -f "rviz2" 2>/dev/null || true
pkill -TERM -f "robot_state_publisher" 2>/dev/null || true
wait "${LPID}" 2>/dev/null || true
sleep 2

# Verify moving arm + gripper joints updates TF transforms
xacro "${REPO_ROOT}/ros2_ws/src/mmbot_description/description/mmbot.urdf.xacro" > /tmp/mmbot_cp1.urdf
ros2 run robot_state_publisher robot_state_publisher /tmp/mmbot_cp1.urdf \
  > /tmp/rsp_cp1.log 2>&1 &
RSP_PID=$!
sleep 2

python3 -c "
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import time

rclpy.init()
node = Node('cp1_joint_mover')
pub = node.create_publisher(JointState, '/joint_states', 10)
msg = JointState()
msg.name = [
    'front_left_wheel_joint', 'front_right_wheel_joint',
    'rear_left_wheel_joint', 'rear_right_wheel_joint',
    'arm_base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint',
    'left_finger_joint', 'right_finger_joint',
]
msg.position = [0.0, 0.0, 0.0, 0.0, 0.0, 1.011, 1.743, -1.183, 0.04, 0.04]
for _ in range(50):
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(0.1)
node.destroy_node()
rclpy.shutdown()
" > /dev/null 2>&1 &
PUB_PID=$!
sleep 2

{
  echo "=== TF_ECHO_MOVED_GRASP ==="
  timeout 4s ros2 run tf2_ros tf2_echo base_footprint grasp_frame || true
  echo "=== TF_ECHO_MOVED_FINGERS ==="
  timeout 4s ros2 run tf2_ros tf2_echo gripper_base_link left_finger_link || true
} >> "${REPO_ROOT}/docs/test_logs/CP1_runtime.log" 2>&1

kill "${PUB_PID}" "${RSP_PID}" 2>/dev/null || true
wait "${PUB_PID}" "${RSP_PID}" 2>/dev/null || true

cat "${REPO_ROOT}/docs/test_logs/CP1_runtime.log"
