"""Autonomous mission state machine node for mmbot."""

from enum import Enum
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
import tf2_ros


class MissionState(str, Enum):
    """States of the autonomous mobile manipulation mission."""

    INIT = 'INIT'
    SEARCH = 'SEARCH'
    APPROACH = 'APPROACH'
    PICK = 'PICK'
    TRANSPORT = 'TRANSPORT'
    PLACE = 'PLACE'
    RETURN = 'RETURN'
    DONE = 'DONE'
    FAILED = 'FAILED'


STATE_ORDER = [
    MissionState.INIT,
    MissionState.SEARCH,
    MissionState.APPROACH,
    MissionState.PICK,
    MissionState.TRANSPORT,
    MissionState.PLACE,
    MissionState.RETURN,
    MissionState.DONE,
]


class MissionCoordinator:
    """Testable mission state progression, start-pose storage, and retry logic."""

    def __init__(self, max_retries=2):
        """Initialize state machine in INIT with retry tracking."""
        self.state = MissionState.INIT
        self.max_retries = int(max_retries)
        self.retries = 0
        self.start_pose = None
        self.history = [MissionState.INIT]

    def set_start_pose(self, x, y, yaw):
        """Store initial robot pose at INIT for the final RETURN leg."""
        self.start_pose = (float(x), float(y), float(yaw))

    def step(self, step_fn_map):
        """Execute the handler for the current state and transition or retry."""
        if self.state in (MissionState.DONE, MissionState.FAILED):
            return self.state

        handler = step_fn_map[self.state]
        ok = bool(handler())
        if ok:
            self.retries = 0
            idx = STATE_ORDER.index(self.state)
            self.state = STATE_ORDER[idx + 1]
            self.history.append(self.state)
            return self.state

        self.retries += 1
        if self.retries > self.max_retries:
            self.state = MissionState.FAILED
            self.history.append(self.state)
        return self.state


class MissionManager(Node):
    """Orchestrates Nav2, object_detector, and pick_place through MissionState."""

    def __init__(self):
        """Initialize ROS clients, subscribers, TF buffer, and mission coordinator."""
        super().__init__('mission_manager')
        self.declare_parameter('pickup_nav_pose', [1.45, 0.0, 0.0])
        self.declare_parameter('drop_nav_pose', [0.0, 1.45, 1.5708])
        self.declare_parameter('approach_target_x', 0.50)
        self.declare_parameter('max_retries', 2)

        self.pickup_pose = [float(v) for v in self.get_parameter('pickup_nav_pose').value]
        self.drop_pose = [float(v) for v in self.get_parameter('drop_nav_pose').value]
        self.approach_x = float(self.get_parameter('approach_target_x').value)
        max_retries = int(self.get_parameter('max_retries').value)

        self.coordinator = MissionCoordinator(max_retries=max_retries)
        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.pick_client = self.create_client(Trigger, '/pick_object')
        self.place_client = self.create_client(Trigger, '/place_object')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_detected = None
        self.latest_det_time = 0.0
        self.create_subscription(PoseStamped, '/detected_object', self._det_cb, 10)

    def _det_cb(self, msg):
        self.latest_detected = msg
        self.latest_det_time = time.monotonic()

    def _publish_state(self):
        msg = String()
        msg.data = self.coordinator.state.value
        self.state_pub.publish(msg)

    def _navigate_to(self, x, y, yaw, timeout_sec=90.0):
        if not self.nav_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('/navigate_to_pose action server not available')
            return False

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        send_fut = self.nav_client.send_goal_async(goal)
        while not send_fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.get_logger().warn('Nav2 goal rejected')
            return False

        res_fut = gh.get_result_async()
        t0 = time.monotonic()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > timeout_sec:
                gh.cancel_goal_async()
                self.get_logger().warn('Nav2 goal timed out')
                return False

        status = res_fut.result().status
        return status == GoalStatus.STATUS_SUCCEEDED

    def _call_trigger(self, client, name):
        if not client.wait_for_service(timeout_sec=15.0):
            self.get_logger().error(f'Service {name} unavailable')
            return False
        fut = client.call_async(Trigger.Request())
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        res = fut.result()
        if res is None or not res.success:
            msg = res.message if res else 'no response'
            self.get_logger().warn(f'{name} failed: {msg}')
            return False
        return True

    def _do_init(self):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60.0:
            rclpy.spin_once(self, timeout_sec=0.2)
            ready = (
                self.nav_client.server_is_ready()
                and self.pick_client.service_is_ready()
                and self.place_client.service_is_ready()
                and self.tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time())
            )
            if ready:
                t_wait = time.monotonic()
                while time.monotonic() - t_wait < 4.0:
                    rclpy.spin_once(self, timeout_sec=0.1)
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                tr = tf.transform.translation
                q = tf.transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                self.coordinator.set_start_pose(tr.x, tr.y, yaw)
                self.get_logger().info(
                    f'Stored start_pose=({tr.x:.3f}, {tr.y:.3f}, {yaw:.3f})'
                )
                return True
        return False

    def _do_search(self):
        if not self._navigate_to(*self.pickup_pose):
            return False
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            fresh_det = (time.monotonic() - self.latest_det_time) < 2.0
            if self.latest_detected is not None and fresh_det:
                return True
            tw = Twist()
            tw.angular.z = 0.25
            self.cmd_pub.publish(tw)
        self.cmd_pub.publish(Twist())
        return False

    def _do_approach(self):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 120.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_detected is None:
                continue
            dx = self.latest_detected.pose.position.x
            dy = self.latest_detected.pose.position.y
            if abs(dx - self.approach_x) <= 0.07 and abs(dy) <= 0.08:
                self.cmd_pub.publish(Twist())
                return True
            tw = Twist()
            tw.linear.x = max(-0.15, min(0.20, 0.6 * (dx - self.approach_x)))
            tw.angular.z = max(-0.4, min(0.4, 1.2 * math.atan2(dy, max(0.2, dx))))
            self.cmd_pub.publish(tw)
        self.cmd_pub.publish(Twist())
        return False

    def _do_pick(self):
        self.cmd_pub.publish(Twist())
        return self._call_trigger(self.pick_client, '/pick_object')

    def _do_transport(self):
        return self._navigate_to(*self.drop_pose)

    def _do_place(self):
        return self._call_trigger(self.place_client, '/place_object')

    def _do_return(self):
        if self.coordinator.start_pose is None:
            return False
        return self._navigate_to(*self.coordinator.start_pose)

    def run_mission(self):
        """Run the state machine until DONE or FAILED."""
        handlers = {
            MissionState.INIT: self._do_init,
            MissionState.SEARCH: self._do_search,
            MissionState.APPROACH: self._do_approach,
            MissionState.PICK: self._do_pick,
            MissionState.TRANSPORT: self._do_transport,
            MissionState.PLACE: self._do_place,
            MissionState.RETURN: self._do_return,
        }
        while rclpy.ok() and self.coordinator.state not in (
            MissionState.DONE,
            MissionState.FAILED,
        ):
            self._publish_state()
            self.get_logger().info(f'Executing state: {self.coordinator.state.value}')
            self.coordinator.step(handlers)
        self._publish_state()
        self.get_logger().info(f'Mission finished in state: {self.coordinator.state.value}')
        return self.coordinator.state == MissionState.DONE


def main(args=None):
    """Run MissionManager node."""
    rclpy.init(args=args)
    node = MissionManager()
    try:
        node.run_mission()
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
