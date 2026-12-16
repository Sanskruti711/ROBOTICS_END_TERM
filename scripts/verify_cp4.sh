#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ros2_ws/install/setup.bash"
set -u

mkdir -p "${REPO_ROOT}/docs/test_logs" "${REPO_ROOT}/ros2_ws/src/mmbot_bringup/maps"
ros2 daemon start >/dev/null 2>&1 || true

WORLD_PATH="$(ros2 pkg prefix mmbot_bringup)/share/mmbot_bringup/worlds/mmbot_room.sdf"
MAP_PREFIX="${REPO_ROOT}/ros2_ws/src/mmbot_bringup/maps/mmbot_room"
LOG_LAUNCH="${REPO_ROOT}/docs/test_logs/CP4_launch.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP4_runtime.log"

cleanup() {
  pkill -TERM -P "${LPID:-0}" 2>/dev/null || true
  pkill -TERM -f "gz sim -s" 2>/dev/null || true
  pkill -TERM -f "async_slam_toolbox_node" 2>/dev/null || true
  pkill -TERM -f "ekf_node" 2>/dev/null || true
  pkill -TERM -f "parameter_bridge" 2>/dev/null || true
  pkill -TERM -f "robot_state_publisher" 2>/dev/null || true
  sleep 2
  pkill -KILL -f "gz sim -s" 2>/dev/null || true
}
trap cleanup EXIT

export LIBGL_ALWAYS_SOFTWARE=1

ros2 launch mmbot_bringup slam.launch.yaml \
  "gz_args:=-s -r --headless-rendering ${WORLD_PATH}" \
  > "${LOG_LAUNCH}" 2>&1 &
LPID=$!

# Fast single-process waiter for /odometry/filtered, /map, and map->odom->base_footprint TF
python3 -u -c "
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
import tf2_ros

rclpy.init()
node = Node('cp4_waiter')
got_odom = False
got_map = False

def odom_cb(_):
    global got_odom
    got_odom = True

def map_cb(_):
    global got_map
    got_map = True

node.create_subscription(Odometry, '/odometry/filtered', odom_cb, 10)
map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(OccupancyGrid, '/map', map_cb, map_qos)
buf = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buf, node)

t0 = time.monotonic()
while time.monotonic() - t0 < 60.0:
    rclpy.spin_once(node, timeout_sec=0.2)
    has_tf = buf.can_transform('map', 'odom', rclpy.time.Time()) and \
             buf.can_transform('odom', 'base_footprint', rclpy.time.Time())
    if got_odom and got_map and has_tf:
        print(f'Ready in {time.monotonic() - t0:.1f}s')
        break
else:
    raise SystemExit(f'Timeout waiting: odom={got_odom}, map={got_map}')

node.destroy_node()
rclpy.shutdown()
" > "${LOG_RUNTIME}" 2>&1

{
  echo "=== NODES ==="
  ros2 node list
  echo "=== EKF_ODOM_SAMPLE ==="
  timeout 5s ros2 topic echo /odometry/filtered --once | head -n 20 || true
  echo "=== SCRIPTED_MAPPING_RUN ==="
  python3 -u -c "
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

rclpy.init()
node = Node('cp4_mapper_teleop')
pub = node.create_publisher(Twist, '/cmd_vel', 10)

def drive(vx, wz, secs):
    msg = Twist()
    msg.linear.x = float(vx)
    msg.angular.z = float(wz)
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.05)

# Explore room: sweep forward, rotate, scan drop zone and center
drive(0.30, 0.0, 3.0)
drive(0.0, 0.75, 2.5)
drive(0.30, 0.0, 3.0)
drive(0.0, 0.75, 2.5)
drive(0.30, 0.0, 3.0)
drive(0.0, 0.75, 2.5)
drive(0.0, 0.0, 2.0)
print('Scripted mapping trajectory complete')
node.destroy_node()
rclpy.shutdown()
"
  sleep 3
  echo "=== TF_MAP_TO_ODOM ==="
  timeout 5s ros2 run tf2_ros tf2_echo map odom || true
  echo "=== TF_ODOM_TO_BASE ==="
  timeout 5s ros2 run tf2_ros tf2_echo odom base_footprint || true
  echo "=== VIEW_FRAMES ==="
  ros2 run tf2_tools view_frames -o "${REPO_ROOT}/docs/test_logs/CP4_frames"
  echo "=== SAVE_MAP ==="
  ros2 run nav2_map_server map_saver_cli -f "${MAP_PREFIX}" --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
  ls -la "${REPO_ROOT}/ros2_ws/src/mmbot_bringup/maps"
  cat "${MAP_PREFIX}.yaml"
} >> "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
