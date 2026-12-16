"""Pick-and-place node executing arm and gripper plans through MoveIt 2."""

import math
import time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningOptions,
)
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
import tf2_geometry_msgs
import tf2_ros


ARM_JOINTS = ['arm_base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']
GRIPPER_JOINTS = ['left_finger_joint', 'right_finger_joint']

# Shoulder origin in base_link frame and link lengths matching mmbot.urdf.xacro
SHOULDER_X = -0.04
SHOULDER_Y = 0.0
SHOULDER_Z = 0.46  # mast_base(0.06) + mast(0.34) + arm_base(0.06)
L1 = 0.30
L2 = 0.28
L3 = 0.13  # wrist(0.06) + grasp_frame(0.07)

HOME_JOINTS = [0.0, 0.0, 0.0, 0.0]
PRE_PLACE_JOINTS = [0.0, 0.65, 1.55, -0.63]
PLACE_JOINTS = [0.0, 0.96, 1.66, -1.05]


def compute_arm_ik(x, y, z):
    """Compute analytical 4-DOF joint angles for horizontal grasp at (x, y, z) in base_link."""
    dx_base = x - SHOULDER_X
    dy_base = y - SHOULDER_Y
    yaw = math.atan2(dy_base, dx_base)
    rho = math.hypot(dx_base, dy_base)

    wrist_rho = rho - L3
    wrist_z = z - SHOULDER_Z
    r = math.hypot(wrist_rho, wrist_z)

    min_r = abs(L1 - L2) + 1e-4
    max_r = L1 + L2 - 1e-4
    if r < min_r or r > max_r:
        raise ValueError(
            f'Target ({x:.3f}, {y:.3f}, {z:.3f}) wrist radius {r:.3f}m '
            f'outside workspace [{min_r:.3f}, {max_r:.3f}]'
        )

    cos_elbow = (r * r - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    cos_elbow = max(-1.0, min(1.0, cos_elbow))
    elbow = math.acos(cos_elbow)

    phi = math.atan2(wrist_rho, wrist_z)
    shoulder = phi - math.atan2(L2 * math.sin(elbow), L1 + L2 * math.cos(elbow))
    wrist = (math.pi / 2.0) - (shoulder + elbow)

    # Clamp small numerical overshoot at joint bounds
    yaw = max(-3.14, min(3.14, yaw))
    shoulder = max(-1.57, min(2.09, shoulder))
    elbow = max(-2.35, min(2.35, elbow))
    wrist = max(-2.09, min(2.09, wrist))
    return [yaw, shoulder, elbow, wrist]


class PickPlaceNode(Node):
    """Provides /pick_object and /place_object services via MoveIt 2."""

    def __init__(self):
        """Initialize MoveGroup action client, TF2 buffer, and ROS services."""
        super().__init__('pick_place')
        self.declare_parameter('grasp_width', 0.013)
        self.declare_parameter('open_width', 0.040)
        self.declare_parameter('fallback_target_xyz', [0.48, 0.0, 0.36])

        self.grasp_width = float(self.get_parameter('grasp_width').value)
        self.open_width = float(self.get_parameter('open_width').value)
        self.fallback_xyz = list(self.get_parameter('fallback_target_xyz').value)

        self.cb_group = ReentrantCallbackGroup()
        self.move_client = ActionClient(
            self, MoveGroup, '/move_action', callback_group=self.cb_group
        )
        self.attach_pub = self.create_publisher(Empty, '/gripper/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/gripper/detach', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_detected = None
        self.create_subscription(
            PoseStamped,
            '/detected_object',
            self._detected_cb,
            10,
            callback_group=self.cb_group,
        )

        self.create_service(
            Trigger, '/pick_object', self._pick_cb, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, '/place_object', self._place_cb, callback_group=self.cb_group
        )
        self._detach_ticks = 0
        self._init_detach_timer = self.create_timer(2.0, self._initial_detach)
        self.get_logger().info('PickPlaceNode ready (/pick_object, /place_object)')

    def _initial_detach(self):
        self.detach_pub.publish(Empty())
        self._detach_ticks += 1
        if self._detach_ticks >= 5:
            self._init_detach_timer.cancel()

    def _detected_cb(self, msg):
        self.latest_detected = msg

    def _get_target_in_base_link(self):
        if self.latest_detected is None:
            self.get_logger().warn(
                f'No /detected_object received; using fallback {self.fallback_xyz}'
            )
            return tuple(self.fallback_xyz)

        pose = self.latest_detected
        if pose.header.frame_id and pose.header.frame_id != 'base_link':
            tf = self.tf_buffer.lookup_transform(
                'base_link', pose.header.frame_id, rclpy.time.Time()
            )
            pose = tf2_geometry_msgs.do_transform_pose_stamped(pose, tf)
        return (
            float(pose.pose.position.x),
            float(pose.pose.position.y),
            float(pose.pose.position.z),
        )

    def _move_group_joints(
        self, group_name, joint_names, positions, velocity_scale=0.5, lock_yaw=None
    ):
        if not self.move_client.wait_for_server(timeout_sec=15.0):
            return False, 'MoveGroup /move_action server unavailable'

        req = MotionPlanRequest()
        req.group_name = group_name
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = float(velocity_scale)
        req.max_acceleration_scaling_factor = float(velocity_scale)

        constraints = Constraints()
        for name, pos in zip(joint_names, positions):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.015
            jc.tolerance_below = 0.015
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints.append(constraints)

        if lock_yaw is not None:
            pc = Constraints()
            yc = JointConstraint()
            yc.joint_name = 'arm_base_joint'
            yc.position = float(lock_yaw)
            yc.tolerance_above = 0.03
            yc.tolerance_below = 0.03
            yc.weight = 1.0
            pc.joint_constraints.append(yc)
            req.path_constraints = pc

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = False

        send_fut = self.move_client.send_goal_async(goal)
        while not send_fut.done():
            time.sleep(0.05)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            return False, f'MoveGroup rejected goal for {group_name}'

        res_fut = gh.get_result_async()
        while not res_fut.done():
            time.sleep(0.05)
        code = res_fut.result().result.error_code.val
        if code != 1:
            return False, f'MoveGroup failed for {group_name} with error_code={code}'
        return True, 'ok'

    def _pick_cb(self, _req, resp):
        try:
            tx, ty, tz = self._get_target_in_base_link()
            self.get_logger().info(
                f'Picking object at base_link=({tx:.3f}, {ty:.3f}, {tz:.3f})'
            )
            pre_grasp = compute_arm_ik(tx, ty, tz + 0.10)
            grasp = compute_arm_ik(tx, ty, tz + 0.002)
            lift = compute_arm_ik(tx, ty, tz + 0.16)
        except Exception as exc:
            resp.success = False
            resp.message = f'IK/target error: {exc}'
            return resp

        yaw_lock = grasp[0]
        steps = [
            (
                'open gripper', 'gripper', GRIPPER_JOINTS,
                [self.open_width, self.open_width], 0.6, None,
            ),
            ('pre-grasp', 'arm', ARM_JOINTS, pre_grasp, 0.5, None),
            ('grasp', 'arm', ARM_JOINTS, grasp, 0.30, yaw_lock),
            (
                'close gripper', 'gripper', GRIPPER_JOINTS,
                [self.grasp_width, self.grasp_width], 0.25, None,
            ),
            ('lift', 'arm', ARM_JOINTS, lift, 0.35, yaw_lock),
        ]
        for label, group, jnames, jvals, scale, ylock in steps:
            self.get_logger().info(f'Pick step: {label}')
            if label == 'open gripper':
                self.detach_pub.publish(Empty())
            ok, msg = self._move_group_joints(group, jnames, jvals, scale, lock_yaw=ylock)
            if not ok:
                resp.success = False
                resp.message = f'Pick failed at {label}: {msg}'
                return resp
            if label == 'close gripper':
                time.sleep(0.6)
                self.attach_pub.publish(Empty())
                time.sleep(0.2)

        resp.success = True
        resp.message = 'Object grasped and lifted'
        return resp

    def _place_cb(self, _req, resp):
        steps = [
            ('pre-place', 'arm', ARM_JOINTS, PRE_PLACE_JOINTS, 0.5),
            ('place', 'arm', ARM_JOINTS, PLACE_JOINTS, 0.35),
            (
                'release gripper', 'gripper', GRIPPER_JOINTS,
                [self.open_width, self.open_width], 0.6,
            ),
            ('retreat', 'arm', ARM_JOINTS, PRE_PLACE_JOINTS, 0.5),
            ('home', 'arm', ARM_JOINTS, HOME_JOINTS, 0.5),
        ]
        for label, group, jnames, jvals, scale in steps:
            self.get_logger().info(f'Place step: {label}')
            if label == 'release gripper':
                self.detach_pub.publish(Empty())
                time.sleep(0.2)
            ok, msg = self._move_group_joints(group, jnames, jvals, scale)
            if not ok:
                resp.success = False
                resp.message = f'Place failed at {label}: {msg}'
                return resp
            if label == 'release gripper':
                time.sleep(0.4)

        resp.success = True
        resp.message = 'Object placed and arm returned home'
        return resp


def main(args=None):
    """Run PickPlaceNode with a MultiThreadedExecutor."""
    rclpy.init(args=args)
    node = PickPlaceNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
