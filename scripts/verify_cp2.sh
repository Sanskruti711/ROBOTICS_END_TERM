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
LOG_LAUNCH="${REPO_ROOT}/docs/test_logs/CP2_launch.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP2_runtime.log"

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

START_EPOCH="$(date +%s)"
ros2 launch mmbot_bringup gazebo.launch.yaml \
  "gz_args:=-s -r --headless-rendering ${WORLD_PATH}" \
  > "${LOG_LAUNCH}" 2>&1 &
LPID=$!

# Wait until Gazebo spawns robot and clock + sensors start publishing
for _ in $(seq 1 30); do
  if timeout 2s ros2 topic echo /clock --once >/dev/null 2>&1 && \
     timeout 2s ros2 topic echo /scan --once >/dev/null 2>&1; then
    break
  fi
  sleep 1
done

{
  echo "=== START_TIME ==="
  date -u
  echo "=== NODES ==="
  ros2 node list
  echo "=== TOPICS ==="
  ros2 topic list
  echo "=== SENSOR_RATE_AND_FRAME_CHECK ==="
  python3 -u -c "
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, Imu, Image, CameraInfo

rclpy.init()
node = Node('cp2_sensor_checker')
counts = {
    '/clock': 0,
    '/scan': 0,
    '/imu/data': 0,
    '/camera/image_raw': 0,
    '/camera/depth/image_raw': 0,
    '/camera/camera_info': 0,
}
info = {}

def cb(topic):
    def _inner(msg):
        counts[topic] += 1
        if topic not in info:
            if topic == '/clock':
                info[topic] = f'sim_sec={msg.clock.sec}'
            elif topic == '/scan':
                info[topic] = f'frame_id={msg.header.frame_id}, ranges={len(msg.ranges)}'
            elif topic == '/imu/data':
                info[topic] = f'frame_id={msg.header.frame_id}'
            elif topic in ('/camera/image_raw', '/camera/depth/image_raw'):
                info[topic] = f'frame_id={msg.header.frame_id}, {msg.width}x{msg.height}, enc={msg.encoding}'
            elif topic == '/camera/camera_info':
                info[topic] = f'frame_id={msg.header.frame_id}, {msg.width}x{msg.height}'
    return _inner

node.create_subscription(Clock, '/clock', cb('/clock'), 10)
node.create_subscription(LaserScan, '/scan', cb('/scan'), qos_profile_sensor_data)
node.create_subscription(Imu, '/imu/data', cb('/imu/data'), qos_profile_sensor_data)
node.create_subscription(Image, '/camera/image_raw', cb('/camera/image_raw'), qos_profile_sensor_data)
node.create_subscription(Image, '/camera/depth/image_raw', cb('/camera/depth/image_raw'), qos_profile_sensor_data)
node.create_subscription(CameraInfo, '/camera/camera_info', cb('/camera/camera_info'), qos_profile_sensor_data)

t0 = time.monotonic()
duration = 12.0
while time.monotonic() - t0 < duration:
    rclpy.spin_once(node, timeout_sec=0.05)

elapsed = time.monotonic() - t0
failed = False
for topic, count in counts.items():
    hz = count / elapsed
    print(f'{topic}: count={count}, hz={hz:.2f}, meta={info.get(topic, \"NONE\")}')
    if count < 5:
        failed = True

node.destroy_node()
rclpy.shutdown()
if failed:
    raise SystemExit(1)
"
} > "${LOG_RUNTIME}" 2>&1

# Wait until at least 60s have elapsed since launch to verify no crash
ELAPSED=$(( $(date +%s) - START_EPOCH ))
if [ "${ELAPSED}" -lt 60 ]; then
  sleep $(( 60 - ELAPSED ))
fi

TOTAL_ELAPSED=$(( $(date +%s) - START_EPOCH ))
{
  echo "=== 60S_SOAK_CHECK ==="
  echo "ELAPSED_SEC=${TOTAL_ELAPSED}"
  if kill -0 "${LPID}" 2>/dev/null && pgrep -f "gz sim -s" >/dev/null 2>&1; then
    echo "ALIVE_AT_60S=true"
  else
    echo "ALIVE_AT_60S=false"
    exit 1
  fi
  echo "=== END_TIME ==="
  date -u
} >> "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
