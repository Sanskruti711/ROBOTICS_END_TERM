"""RGB-D HSV object detector node for mmbot."""

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import tf2_geometry_msgs
import tf2_ros


def detect_red_object(
    bgr_image,
    depth_image,
    fx,
    fy,
    cx,
    cy,
    object_half_depth=0.025,
    min_area=40.0,
    min_depth=0.15,
    max_depth=4.0,
):
    """Segment red target in HSV and deproject its 3D center into optical frame."""
    hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
    mask_low = cv2.inRange(hsv, np.array([0, 100, 70]), np.array([12, 255, 255]))
    mask_high = cv2.inRange(hsv, np.array([168, 100, 70]), np.array([179, 255, 255]))
    mask = cv2.bitwise_or(mask_low, mask_high)

    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    largest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest)
    if area < min_area:
        return None

    moments = cv2.moments(largest)
    if moments['m00'] <= 0.0:
        return None

    u = moments['m10'] / moments['m00']
    v = moments['m01'] / moments['m00']

    contour_mask = np.zeros(mask.shape, dtype=np.uint8)
    cv2.drawContours(contour_mask, [largest], -1, 255, thickness=-1)
    if area > 120.0:
        eroded = cv2.erode(contour_mask, kernel, iterations=1)
        if np.any(eroded > 0):
            contour_mask = eroded

    depth_m = depth_image.astype(np.float32)
    if depth_image.dtype == np.uint16:
        depth_m = depth_m * 0.001

    depths = depth_m[contour_mask > 0]
    valid = depths[np.isfinite(depths) & (depths >= min_depth) & (depths <= max_depth)]
    if valid.size == 0:
        return None

    # Use median surface depth plus half-depth offset to estimate cube center
    z_center = float(np.median(valid)) + float(object_half_depth)
    x_opt = (u - cx) * z_center / fx
    y_opt = (v - cy) * z_center / fy
    return float(x_opt), float(y_opt), float(z_center)


class ObjectDetector(Node):
    """Detect the red target object and publish PoseStamped on /detected_object."""

    def __init__(self):
        """Initialize subscriptions, TF2 buffer, and /detected_object publisher."""
        super().__init__('object_detector')
        self.declare_parameter('output_frame', 'base_link')
        self.declare_parameter('object_half_depth', 0.025)
        self.declare_parameter('min_contour_area', 40.0)
        self.declare_parameter('min_depth', 0.15)
        self.declare_parameter('max_depth', 4.0)

        self.output_frame = self.get_parameter('output_frame').value
        self.object_half_depth = float(self.get_parameter('object_half_depth').value)
        self.min_area = float(self.get_parameter('min_contour_area').value)
        self.min_depth = float(self.get_parameter('min_depth').value)
        self.max_depth = float(self.get_parameter('max_depth').value)

        self.bridge = CvBridge()
        self.camera_info = None
        self.latest_depth_msg = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(PoseStamped, '/detected_object', 10)
        self.create_subscription(
            CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, '/camera/depth/image_raw', self._depth_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, '/camera/image_raw', self._rgb_cb, qos_profile_sensor_data
        )
        self.get_logger().info(f'ObjectDetector ready (output_frame={self.output_frame})')

    def _info_cb(self, msg):
        self.camera_info = msg

    def _depth_cb(self, msg):
        self.latest_depth_msg = msg

    def _rgb_cb(self, rgb_msg):
        if self.camera_info is None or self.latest_depth_msg is None:
            return

        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        depth = self.bridge.imgmsg_to_cv2(self.latest_depth_msg, desired_encoding='passthrough')

        fx = float(self.camera_info.k[0])
        cx = float(self.camera_info.k[2])
        fy = float(self.camera_info.k[4])
        cy = float(self.camera_info.k[5])
        if fx <= 0.0 or fy <= 0.0:
            return

        coords = detect_red_object(
            bgr,
            depth,
            fx,
            fy,
            cx,
            cy,
            object_half_depth=self.object_half_depth,
            min_area=self.min_area,
            min_depth=self.min_depth,
            max_depth=self.max_depth,
        )
        if coords is None:
            return

        src_frame = rgb_msg.header.frame_id or 'camera_optical_frame'
        pose_opt = PoseStamped()
        pose_opt.header.stamp = rgb_msg.header.stamp
        pose_opt.header.frame_id = src_frame
        pose_opt.pose.position.x = coords[0]
        pose_opt.pose.position.y = coords[1]
        pose_opt.pose.position.z = coords[2]
        pose_opt.pose.orientation.w = 1.0

        try:
            transform = self.tf_buffer.lookup_transform(
                self.output_frame, src_frame, rclpy.time.Time()
            )
            pose_out = tf2_geometry_msgs.do_transform_pose_stamped(pose_opt, transform)
            pose_out.header.stamp = rgb_msg.header.stamp
            pose_out.header.frame_id = self.output_frame
            self.pub.publish(pose_out)
        except Exception as exc:
            self.get_logger().debug(f'TF lookup failed: {exc}')


def main(args=None):
    """Run the ObjectDetector ROS 2 node."""
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
