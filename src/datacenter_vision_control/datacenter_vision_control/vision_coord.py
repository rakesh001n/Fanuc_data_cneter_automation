"""Locate buttons from RGB pixels and latest registered depth while stationary."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs  # Registers PointStamped with the TF2 buffer.
import numpy as np


SOURCE_FRAME = 'wrist_camera_optical'
TARGET_FRAME = 'crx_base_link'


class VisionCoord(Node):

    def __init__(self):
        super().__init__('vision_coord')

        self.bridge = CvBridge()

        # Initialize variables
        self.depth_image = None
        self.depth_header = None
        self.k_matrix = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_pub = self.create_publisher(Float32MultiArray, '/hdd_xyz', 10)
        self.target_pub = self.create_publisher(PointStamped, '/hdd_btn_target', 10)

        # Depth image subscriber
        self.image_subscriber = self.create_subscription(
            Image,
            '/bay/depth/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        # HDD center subscriber
        self._hdd_center = self.create_subscription(
            PointStamped,
            '/hdd_btn_center',
            self.hdd_center_callback,
            qos_profile_sensor_data
        )

        # Camera intrinsic subscriber
        self.camera_info_subscriber = self.create_subscription(
            CameraInfo,
            '/bay/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data
        )

    def image_callback(self, msg):

        self.depth_image = None
        self.depth_header = None
        if msg.encoding != '32FC1' or msg.header.frame_id != SOURCE_FRAME:
            self.get_logger().warning(
                f'Expected 32FC1 depth in {SOURCE_FRAME}; received '
                f'{msg.encoding} in {msg.header.frame_id!r}', throttle_duration_sec=5.0)
            return
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            self.get_logger().warning('Zero depth timestamp means latest in TF2; skipping',
                                      throttle_duration_sec=5.0)
            return

        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )

            self.depth_header = msg.header
        except (CvBridgeError, ValueError, TypeError) as e:
            self.get_logger().warning(
                f'Error converting depth image: {e}', throttle_duration_sec=5.0
            )

    def hdd_center_callback(self, msg):

        if self.k_matrix is None or self.depth_image is None:
            self.get_logger().warning('Waiting for camera intrinsics and valid depth',
                                      throttle_duration_sec=5.0)
            return
        xyz = self.get_coord(self.k_matrix, self.depth_image, (msg.point.x, msg.point.y))
        if xyz is None:
            self.get_logger().warning('Invalid pixel, depth or camera intrinsics',
                                      throttle_duration_sec=5.0)
            return
        x, y, z = xyz
        self.get_logger().info(f'Camera XYZ: X={x:.6f}, Y={y:.6f}, Z={z:.6f}')
        self.camera_pub.publish(Float32MultiArray(data=xyz.tolist()))
        target = self.camera_to_base(xyz)
        if target is not None:
            p = target.point
            self.get_logger().info(f'CRX Base XYZ: X={p.x:.6f}, Y={p.y:.6f}, Z={p.z:.6f}')
            self.target_pub.publish(target)

    def camera_to_base(self, xyz):
        point = PointStamped()
        point.header = self.depth_header
        point.point.x, point.point.y, point.point.z = map(float, xyz)
        try:
            # The default zero timeout checks the buffer without waiting for TF.
            target = self.tf_buffer.transform(point, TARGET_FRAME)
        except TransformException as exc:
            self.get_logger().warning(f'Timestamped TF unavailable: {exc}',
                                      throttle_duration_sec=5.0)
            return None
        if not np.isfinite([target.point.x, target.point.y, target.point.z]).all():
            self.get_logger().warning('Non-finite transformed point', throttle_duration_sec=5.0)
            return None
        target.header.stamp = point.header.stamp
        return target

    def camera_info_callback(self, msg):

        self.k_matrix = np.array(msg.k).reshape(3, 3)

    def get_coord(self, k_matrix, depth_image, hdd_center):

        # Extract intrinsic parameters
        fx = k_matrix[0, 0]
        fy = k_matrix[1, 1]
        cx = k_matrix[0, 2]
        cy = k_matrix[1, 2]

        # Validate camera parameters
        if not np.isfinite(k_matrix).all():
            return None

        if fx <= 0 or fy <= 0:
            return None

        # Get pixel coordinates
        if len(hdd_center) != 2:
            return None
        u, v = hdd_center

        if not np.isfinite([u, v]).all():
            return None

        # Convert to integer for array indexing
        px = round(u)
        py = round(v)

        # Validate depth image
        if depth_image.ndim != 2:
            return None

        height, width = depth_image.shape

        # Validate pixel boundaries
        if not (0 <= u < width and 0 <= v < height and px < width and py < height):
            return None

        # Retrieve depth value
        Z = float(depth_image[py, px])

        # Validate depth value
        if not np.isfinite(Z) or Z <= 0:
            return None

        # Calculate 3D coordinates
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy

        xyz = np.array([X, Y, Z])
        return xyz if np.isfinite(xyz).all() else None


def main(args=None):

    rclpy.init(args=args)
    node = VisionCoord()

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
