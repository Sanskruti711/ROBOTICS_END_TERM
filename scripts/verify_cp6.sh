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
LOG_GZ="${REPO_ROOT}/docs/test_logs/CP6_gazebo.log"
LOG_DET="${REPO_ROOT}/docs/test_logs/CP6_detector.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP6_runtime.log"

cleanup() {
  pkill -TERM -P "${GZ_PID:-0}" 2>/dev/null || true
  pkill -TERM -P "${DET_PID:-0}" 2>/dev/null || true
  pkill -TERM -f "gz sim -s" 2>/dev/null || true
  pkill -TERM -f "object_detector" 2>/dev/null || true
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

ros2 launch mmbot_mission object_detector.launch.yaml \
  output_frame:=base_link \
  > "${LOG_DET}" 2>&1 &
DET_PID=$!

python3 -u -c "
import math
import re
import subprocess
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist

rclpy.init()
node = Node('cp6_detector_verifier')
latest_det = None
det_count = 0

def det_cb(msg):
    global latest_det, det_count
    latest_det = msg
    det_count += 1

node.create_subscription(PoseStamped, '/detected_object', det_cb, 10)
cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)

# Wait for initial detection
t0 = time.monotonic()
while det_count < 3 and time.monotonic() - t0 < 60.0:
    rclpy.spin_once(node, timeout_sec=0.2)
assert det_count >= 3, 'No /detected_object messages received'
print(f'Detector active in {time.monotonic() - t0:.1f}s')

def get_gz_poses():
    out = subprocess.check_output(
        ['gz', 'topic', '-e', '-t', '/world/mmbot_room/pose/info', '-n', '1'],
        text=True,
        timeout=10,
    )
    poses = {}
    blocks = out.split('pose {')
    for blk in blocks[1:]:
        m_name = re.search(r'name:\s*\"([^\"]+)\"', blk)
        if not m_name:
            continue
        name = m_name.group(1)
        if name not in ('mmbot', 'target_box'):
            continue
        def grab(section, field, default=0.0):
            sec_m = re.search(section + r'\s*\{([^}]+)\}', blk)
            if not sec_m:
                return default
            f_m = re.search(field + r':\s*([-+0-9.eE]+)', sec_m.group(1))
            return float(f_m.group(1)) if f_m else default
        px = grab('position', 'x')
        py = grab('position', 'y')
        pz = grab('position', 'z')
        qx = grab('orientation', 'x')
        qy = grab('orientation', 'y')
        qz = grab('orientation', 'z')
        qw = grab('orientation', 'w', 1.0)
        poses[name] = (px, py, pz, qx, qy, qz, qw)
    return poses

def quat_conj_rotate(q, v):
    # Rotate world vector v by conjugate of unit quaternion q (world -> body)
    qx, qy, qz, qw = q
    iqx, iqy, iqz, iqw = -qx, -qy, -qz, qw
    vx, vy, vz = v
    # q_inv * v
    tx = iqw * vx + iqy * vz - iqz * vy
    ty = iqw * vy + iqz * vx - iqx * vz
    tz = iqw * vz + iqx * vy - iqy * vx
    tw = -iqx * vx - iqy * vy - iqz * vz
    # * q
    rx = tx * qw + tw * qx + ty * qz - tz * qy
    ry = ty * qw + tw * qy + tz * qx - tx * qz
    rz = tz * qw + tw * qz + tx * qy - ty * qx
    return rx, ry, rz

def check_pose(label):
    global latest_det, det_count
    det_count = 0
    latest_det = None
    t_wait = time.monotonic()
    while det_count < 2 and time.monotonic() - t_wait < 15.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    assert latest_det is not None, f'No detection at {label}'
    poses = get_gz_poses()
    assert 'mmbot' in poses and 'target_box' in poses, f'Missing gz poses: {poses.keys()}'
    mx, my, mz, qx, qy, qz, qw = poses['mmbot']
    tx, ty, tz, *_ = poses['target_box']
    # base_link is 0.12m above base_footprint (mmbot model origin)
    bx, by, bz = quat_conj_rotate((qx, qy, qz, qw), (tx - mx, ty - my, tz - mz))
    gt_base_link = (bx, by, bz - 0.12)
    det = (
        latest_det.pose.position.x,
        latest_det.pose.position.y,
        latest_det.pose.position.z,
    )
    err = math.sqrt(sum((a - b) ** 2 for a, b in zip(det, gt_base_link)))
    print(
        f'{label}: mmbot=({mx:.3f},{my:.3f}), '
        f'det_base_link=({det[0]:.3f},{det[1]:.3f},{det[2]:.3f}), '
        f'gt_base_link=({gt_base_link[0]:.3f},{gt_base_link[1]:.3f},{gt_base_link[2]:.3f}), '
        f'err={err * 100.0:.2f} cm'
    )
    assert err <= 0.03, f'{label} pose error {err:.4f}m > 0.03m'

def drive(vx, wz, secs):
    msg = Twist()
    msg.linear.x = float(vx)
    msg.angular.z = float(wz)
    t0_d = time.monotonic()
    while time.monotonic() - t0_d < secs:
        cmd_pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.05)
    cmd_pub.publish(Twist())
    for _ in range(15):
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.05)

check_pose('Approach_Pose_1_Start')
drive(0.30, 0.0, 3.0)
check_pose('Approach_Pose_2_Mid')
drive(0.25, 0.18, 2.5)
check_pose('Approach_Pose_3_Offset_Yaw')

node.destroy_node()
rclpy.shutdown()
print('CP6_OBJECT_DETECTOR_3_POSES_PASSED')
" > "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
