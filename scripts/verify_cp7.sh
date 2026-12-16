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
LOG_GZ="${REPO_ROOT}/docs/test_logs/CP7_gazebo.log"
LOG_MG="${REPO_ROOT}/docs/test_logs/CP7_move_group.log"
LOG_RUNTIME="${REPO_ROOT}/docs/test_logs/CP7_runtime.log"

cleanup() {
  pkill -TERM -P "${GZ_PID:-0}" 2>/dev/null || true
  pkill -TERM -P "${MG_PID:-0}" 2>/dev/null || true
  pkill -TERM -f "gz sim -s" 2>/dev/null || true
  pkill -TERM -f "move_group" 2>/dev/null || true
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

ros2 launch mmbot_moveit_config move_group.launch.yaml \
  > "${LOG_MG}" 2>&1 &
MG_PID=$!

python3 -u -c "
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState

rclpy.init()
node = Node('cp7_moveit_verifier')
client = ActionClient(node, MoveGroup, '/move_action')
arm_ac = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
grip_ac = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
latest_js = None
node.create_subscription(JointState, '/joint_states', lambda m: globals().__setitem__('latest_js', m), 10)

t0 = time.monotonic()
while (
    not client.server_is_ready()
    or not arm_ac.server_is_ready()
    or not grip_ac.server_is_ready()
    or latest_js is None
) and time.monotonic() - t0 < 90.0:
    rclpy.spin_once(node, timeout_sec=0.2)
assert client.server_is_ready(), 'Timeout waiting for /move_action'
assert arm_ac.server_is_ready(), 'Timeout waiting for arm_controller action'
assert grip_ac.server_is_ready(), 'Timeout waiting for gripper_controller action'
assert latest_js is not None, 'No /joint_states'
time.sleep(2.0)
print(f'move_group and controllers ready in {time.monotonic() - t0:.1f}s')

def move_joints(group, targets, label):
    req = MotionPlanRequest()
    req.group_name = group
    req.num_planning_attempts = 5
    req.allowed_planning_time = 5.0
    req.max_velocity_scaling_factor = 0.6
    req.max_acceleration_scaling_factor = 0.6
    c = Constraints()
    for jname, jval in targets.items():
        jc = JointConstraint()
        jc.joint_name = jname
        jc.position = float(jval)
        jc.tolerance_above = 0.02
        jc.tolerance_below = 0.02
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    req.goal_constraints.append(c)

    goal = MoveGroup.Goal()
    goal.request = req
    goal.planning_options = PlanningOptions()
    goal.planning_options.plan_only = False

    fut = client.send_goal_async(goal)
    while not fut.done():
        rclpy.spin_once(node, timeout_sec=0.1)
    gh = fut.result()
    assert gh.accepted, f'{label} rejected'
    rfut = gh.get_result_async()
    while not rfut.done():
        rclpy.spin_once(node, timeout_sec=0.1)
    res = rfut.result().result
    print(f'{label}: error_code={res.error_code.val}')
    assert res.error_code.val == 1, f'{label} MoveIt error_code={res.error_code.val}'
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    pos = dict(zip(latest_js.name, latest_js.position))
    for jname, jval in targets.items():
        err = abs(pos[jname] - jval)
        print(f'  {jname}: target={jval:.3f}, actual={pos[jname]:.3f}, err={err:.4f}')
        assert err < 0.08, f'{label} {jname} err={err:.4f}'

arm_joints = ['arm_base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']
move_joints('arm', dict(zip(arm_joints, [0.0, 0.65, 1.55, -0.63])), 'Pre_Grasp')
move_joints('arm', dict(zip(arm_joints, [0.0, 1.011, 1.743, -1.183])), 'Grasp')
move_joints('gripper', {'left_finger_joint': 0.04, 'right_finger_joint': 0.04}, 'Gripper_Open')
move_joints('gripper', {'left_finger_joint': 0.015, 'right_finger_joint': 0.015}, 'Gripper_Close')
move_joints('arm', dict(zip(arm_joints, [0.0, 0.0, 0.0, 0.0])), 'Home')

node.destroy_node()
rclpy.shutdown()
print('CP7_MOVEIT_PLAN_AND_EXECUTE_PASSED')
" > "${LOG_RUNTIME}" 2>&1

cat "${LOG_RUNTIME}"
