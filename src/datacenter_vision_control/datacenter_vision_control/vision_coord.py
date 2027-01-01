"""Locate a button and its face normal using capture-matched registered depth."""

from builtins import ValueError

import cv2
import message_filters
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32MultiArray, Int32
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped, PolygonStamped, Vector3Stamped
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs  # Registers PointStamped with the TF2 buffer.
import numpy as np


SOURCE_FRAME = 'wrist_camera_optical'
TARGET_FRAME = 'crx_base_link'


def face_normal(depth, corners, k):
    """Fit the marker interior in optical coordinates; normal points into the rack."""
    if (corners.shape != (4, 2) or not np.isfinite(corners).all()
            or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0):
        return None
    if np.any(corners < 0) or np.any(corners >= depth.shape[::-1]):
        return None
    # Stay inside the printed label to exclude neighboring geometry at its edges.
    polygon = np.rint(0.8 * corners + 0.2 * corners.mean(axis=0)).astype(np.int32)
    if not cv2.isContourConvex(polygon):
        return None
    mask = np.zeros(depth.shape, dtype=np.uint8)
    cv2.fillConvexPoly(mask, polygon, 1)
    v, u = np.nonzero(mask)
    z = depth[v, u].astype(float)
    valid = np.isfinite(z) & (z > 0)
    if valid.sum() < max(9, 0.8 * len(z)):
        return None
    u, v, z = u[valid], v[valid], z[valid]
    points = np.column_stack(((u-k[0, 2])*z/k[0, 0], (v-k[1, 2])*z/k[1, 1], z))
    center = points.mean(axis=0)
    _, s, axes = np.linalg.svd(points - center, full_matrices=False)
    if s[1] < 0.001 or s[2] > 0.15 * s[1]:
        return None
    normal = axes[-1]
    incidence = normal @ center / np.linalg.norm(center)
    if abs(incidence) < 0.4:
        return None
    return normal if incidence > 0 else -normal


class VisionCoord(Node):

    def __init__(self):
        super().__init__('vision_coord')

        self.bridge = CvBridge()

        # Initialize variables
        self.depth_image = None
        self.depth_header = None
        self.k_matrix = None
        self.info_size = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_pub = self.create_publisher(Float32MultiArray, '/hdd_xyz', 10)
        self.target_pub = self.create_publisher(PointStamped, '/hdd_btn_target', 10)
        self.normal_pub = self.create_publisher(Vector3Stamped, '/hdd_face_inward', 10)
        bay_id = self.declare_parameter('bay_id', -1).value
        if not -1 <= bay_id <= 23:
            raise ValueError('bay_id must be -1 (unscoped preview) or 0..23')
        self.bind_bay(bay_id)
        if self.declare_parameter('selectable_bays', False).value:
            self.create_subscription(Int32, '/dashboard/hdd/selected_bay', self.select_bay,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.camera_info_subscriber = self.create_subscription(
            CameraInfo, '/bay/camera_info', self.camera_info_callback, qos_profile_sensor_data)

    def select_bay(self, msg):
        if msg.data == self.bay_id or msg.data not in range(24):
            return
        for subscriber in self.pixel_subscribers:
            self.destroy_subscription(subscriber.sub)
        for publisher in (self.selected_target, self.selected_normal):
            if publisher is not None:
                self.destroy_publisher(publisher)
        self.bind_bay(msg.data)

    def bind_bay(self, bay_id):
        self.bay_id = bay_id
        prefix = f'/bay/id_{bay_id}' if bay_id >= 0 else ''
        self.selected_target = self.create_publisher(PointStamped, prefix+'/target', 10) if prefix else None
        self.selected_normal = self.create_publisher(Vector3Stamped, prefix+'/inward', 10) if prefix else None

        # Depth image subscriber
        def subscriber(msg_type, topic):
            return message_filters.Subscriber(self, msg_type, topic,
                                              qos_profile=qos_profile_sensor_data)

        depth = subscriber(Image, '/bay/depth/image_raw')
        center = subscriber(PointStamped, prefix+'/center' if prefix else '/hdd_btn_center')
        corners = subscriber(PolygonStamped, prefix+'/pixels' if prefix else '/hdd_face_pixels')
        self.pixel_subscribers = (depth, center, corners)
        # Cache depth across detector inference latency; never substitute newer depth.
        self.center_sync = message_filters.TimeSynchronizer([depth, center], 48)
        self.center_sync.registerCallback(self.matched_center)
        self.normal_sync = message_filters.TimeSynchronizer([depth, corners], 48)
        self.normal_sync.registerCallback(self.matched_normal)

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

    def matched_center(self, depth, center):
        self.image_callback(depth)
        if (center.header.frame_id == SOURCE_FRAME and self.depth_image is not None
                and self.depth_image.shape == self.info_size):
            self.hdd_center_callback(center)

    def matched_normal(self, depth, corners):
        self.image_callback(depth)
        if (corners.header.frame_id != SOURCE_FRAME or self.depth_image is None
                or self.depth_image.shape != self.info_size or self.k_matrix is None):
            return
        pixels = np.array([(p.x, p.y) for p in corners.polygon.points])
        normal = face_normal(self.depth_image, pixels, self.k_matrix)
        if normal is None:
            self.get_logger().warning('No reliable depth plane on the selected marker',
                                      throttle_duration_sec=5.0)
            return
        direction = Vector3Stamped(header=depth.header)
        direction.vector.x, direction.vector.y, direction.vector.z = map(float, normal)
        try:
            base = self.tf_buffer.transform(direction, TARGET_FRAME)
        except TransformException as exc:
            self.get_logger().warning(f'No capture-time TF for face normal: {exc}',
                                      throttle_duration_sec=5.0)
            return
        base.header.stamp = depth.header.stamp
        self.normal_pub.publish(base)
        if self.selected_normal:
            self.selected_normal.publish(base)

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
            if self.selected_target:
                self.selected_target.publish(target)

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

        if msg.header.frame_id != SOURCE_FRAME:
            self.info_size = self.k_matrix = None
            return
        self.info_size = (msg.height, msg.width)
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

    init_simulation(args)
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
