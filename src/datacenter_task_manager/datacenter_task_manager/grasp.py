"""Grasp an already-ejected HDD without repeating the button-press sequence."""
import math
import time
from copy import deepcopy
from collections import deque

import message_filters
import numpy as np
import cv2
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs  # Register PointStamped and Vector3Stamped TF2 support.

from .motion import Motion, offset
from .prepress import FRAME, stable_face


class Grasp(Node):
    """Move to the selected bay's ejected HDD and confirm a Gazebo grasp."""

    def __init__(self):
        super().__init__('hdd_grasp')
        self.bay_id = self.declare_parameter('bay_id', 6).value
        if self.bay_id not in range(24):
            raise ValueError('bay_id must be between 0 and 23')

        self.approach = self.declare_parameter('approach_m', 0.05).value
        self.grasp_depth = self.declare_parameter('grasp_depth_m', 0.010).value
        self.wrist_angle = self.declare_parameter(
            'wrist_rotation_angle_rad', math.pi / 2).value
        self.wrist_axis = self.declare_parameter('wrist_rotation_axis', 'x').value
        self.speed = self.declare_parameter('speed_scale', 0.50).value
        self.approach_speed = self.declare_parameter(
            'approach_speed_scale', 0.20).value
        self.gripper_open = self.declare_parameter(
            'gripper_opening_m', 0.035).value
        self.gripper_closed = self.declare_parameter(
            'gripper_closing_m', 0.0).value
        self.marker_to_grasp_xyz = self.declare_parameter(
            'marker_to_grasp_xyz', [0.0, 0.0, 0.0]).value
        self.extract_distance = self.declare_parameter(
            'extract_m', 0.115).value
        self.extraction_speed = self.declare_parameter(
            'extraction_speed_scale', 0.15).value
        self.placement_xyz_base = self.declare_parameter(
            'placement_xyz_base', [0.18, 0.22, 0.13]).value
        self.placement_approach_m = self.declare_parameter(
            'placement_approach_m', 0.08).value
        self.placement_roll = self.declare_parameter(
            'placement_roll_rad', math.pi / 2).value
        self.detection_timeout = self.declare_parameter(
            'detection_timeout_s', 30.0).value
        self.grasp_timeout = self.declare_parameter(
            'grasp_confirmation_timeout_s', 15.0).value
        self.motion_timeout = self.declare_parameter('motion_timeout_s', 300.0).value
        if not math.isfinite(self.motion_timeout) or self.motion_timeout <= 0:
            raise ValueError('motion_timeout_s must be finite and positive')

        self.motion = Motion(self, default_frame=FRAME)
        self.jaw = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 2)
        self.states = self.create_publisher(
            String, '/hdd_grasp/state', qos_profile_sensor_data)
        self.cancelled = False
        self.bay_state = ''
        self.finger_position = None
        self.last_stamp = 0
        self.samples = deque(maxlen=3)
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        prefix = f'/bay/id_{self.bay_id}'
        self.create_subscription(
            String, prefix + '/state', self.state_received, qos)
        self.create_subscription(
            JointState, '/joint_states', self.joints_received, qos_profile_sensor_data)
        self.create_service(Trigger, '/hdd_grasp/cancel', self.cancel)

        rgb = message_filters.Subscriber(
            self, Image, '/bay/image_raw', qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(
            self, Image, '/bay/depth/image_raw',
            qos_profile=qos_profile_sensor_data)
        info = message_filters.Subscriber(
            self, CameraInfo, '/bay/camera_info',
            qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [rgb, depth, info], queue_size=12, slop=0.04)
        self.sync.registerCallback(self.camera_received)

    def param(self, name, default):
        if self.has_parameter(name):
            return self.get_parameter(name).value
        return self.declare_parameter(name, default).value

    def state_received(self, message):
        self.bay_state = message.data

    def joints_received(self, message):
        for name, position in zip(message.name, message.position):
            if name == 'left_finger_joint':
                self.finger_position = position
                break

    @staticmethod
    def marker_normal(depth, corners, camera_matrix):
        """Fit the marker plane and orient its normal toward the camera."""
        height, width = depth.shape[:2]
        polygon = np.rint(
            0.8 * corners + 0.2 * corners.mean(axis=0)).astype(np.int32)
        if not cv2.isContourConvex(polygon):
            return
        mask = np.zeros((height, width), dtype=np.uint8)
        cv2.fillConvexPoly(mask, polygon, 1)
        v, u = np.nonzero(mask)
        z = depth[v, u].astype(float)
        valid = np.isfinite(z) & (z > 0.035) & (z < 2.5)
        if valid.sum() < 12:
            return
        u, v, z = u[valid], v[valid], z[valid]
        fx, fy = camera_matrix[0, 0], camera_matrix[1, 1]
        cx, cy = camera_matrix[0, 2], camera_matrix[1, 2]
        points = np.column_stack((
            (u - cx) * z / fx, (v - cy) * z / fy, z))
        center = np.median(points, axis=0)
        _, singular, axes = np.linalg.svd(
            points - center, full_matrices=False)
        if singular[1] < 0.001 or singular[2] > 0.25 * singular[1]:
            return
        normal = axes[-1]
        if normal @ center < 0:
            normal = -normal
        return center, normal

    def camera_received(self, rgb, depth, info):
        if rgb.header.frame_id != depth.header.frame_id:
            return
        if depth.encoding not in ('16UC1', '32FC1'):
            return
        try:
            image = self.bridge.imgmsg_to_cv2(rgb, desired_encoding='bgr8')
            depth_image = self.bridge.imgmsg_to_cv2(depth).astype(float)
        except CvBridgeError:
            return
        if depth.encoding == '16UC1':
            depth_image *= 0.001
        camera_matrix = np.asarray(info.k, dtype=float).reshape(3, 3)
        if not np.isfinite(camera_matrix).all():
            return
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            parameters = cv2.aruco.DetectorParameters()
        else:
            parameters = cv2.aruco.DetectorParameters_create()
        if hasattr(cv2.aruco, 'ArucoDetector'):
            corners, ids, _ = cv2.aruco.ArucoDetector(
                dictionary, parameters).detectMarkers(image)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                image, dictionary, parameters=parameters)
        if ids is None:
            return
        matches = [
            i for i, marker_id in enumerate(ids.flatten())
            if int(marker_id) == self.bay_id]
        if len(matches) != 1:
            return
        marker_corners = corners[matches[0]].reshape(4, 2).astype(float)
        center_normal = self.marker_normal(
            depth_image, marker_corners, camera_matrix)
        if center_normal is None:
            return
        center, normal = center_normal
        stamp = Time.from_msg(depth.header.stamp).nanoseconds
        if stamp <= self.last_stamp:
            return
        point = PointStamped(header=depth.header)
        point.point.x, point.point.y, point.point.z = map(float, center)
        direction = Vector3Stamped(header=depth.header)
        direction.vector.x, direction.vector.y, direction.vector.z = \
            map(float, normal)
        try:
            point_base = self.tf_buffer.transform(point, FRAME)
            normal_base = self.tf_buffer.transform(direction, FRAME)
        except TransformException:
            return
        position = np.array([
            point_base.point.x, point_base.point.y, point_base.point.z],
            dtype=float)
        direction = np.array([
            normal_base.vector.x, normal_base.vector.y, normal_base.vector.z],
            dtype=float)
        length = np.linalg.norm(direction)
        if not np.isfinite(position).all() or not np.isfinite(direction).all():
            return
        if not np.isclose(length, 1.0, atol=0.03):
            return
        self.last_stamp = stamp
        self.samples.append((position, direction / length))

    def cancel(self, request, response):
        self.cancelled = True
        response.success = True
        response.message = 'Stopping HDD grasp'
        return response

    def until(self, predicate, seconds, reason):
        deadline = time.monotonic() + seconds
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.cancelled:
                raise RuntimeError('cancel requested')
            if predicate():
                return
            if time.monotonic() > deadline:
                raise TimeoutError(reason)
        raise RuntimeError('shutdown')

    def result(self, future):
        self.until(future.done, self.motion_timeout, 'MoveIt request timed out')
        return future.result()

    def jaw_to(self, position):
        self.jaw.publish(Float64MultiArray(data=[float(position)]))

    def state(self, value):
        self.states.publish(String(data=value))
        self.get_logger().info(value)

    def fresh_face(self):
        def ready():
            return len(self.samples) == 3 and stable_face(self.samples) is not None

        self.until(ready, self.detection_timeout,
                   f'No fresh HDD pose for bay {self.bay_id}')
        return stable_face(self.samples)

    def run(self):
        self.state('WAIT_FOR_EJECTION')
        self.until(
            lambda: self.bay_state == 'EJECTED'
            and self.jaw.get_subscription_count() > 0,
            30.0,
            f'Bay {self.bay_id} is not EJECTED or gripper controller is unavailable')
        self.state('EJECTION_CONFIRMED')

        self.state('LOCALIZE_HDD')
        face = self.fresh_face()
        if len(self.marker_to_grasp_xyz) != 3:
            raise RuntimeError('marker_to_grasp_xyz must contain three values')
        face = offset(
            face,
            x=float(self.marker_to_grasp_xyz[0]),
            y=float(self.marker_to_grasp_xyz[1]),
            z=float(self.marker_to_grasp_xyz[2]))
        grasp = offset(face, x=self.grasp_depth)
        grasp = self.motion.rotate_tcp(
            grasp, self.wrist_angle, self.wrist_axis)
        pregrasp = offset(grasp, x=-self.approach)

        self.jaw_to(self.gripper_open)
        self.state('PLAN_PREGRASP')
        self.motion.transit(pregrasp)
        self.state('PREGRASP_REACHED')

        self.state('APPROACH_HDD')
        self.motion.straight(grasp, speed=self.approach_speed)
        self.state('CLOSE_GRIPPER')
        self.jaw_to(self.gripper_closed)

        self.until(
            lambda: self.bay_state == 'GRASPED',
            self.grasp_timeout,
            'Gazebo did not confirm GRASPED; HDD was not attached')
        self.motion.attach()
        self.state('GRASPED')

        self.state('EXTRACT_HDD')
        extraction_target = offset(grasp, x=-self.extract_distance)
        self.motion.straight(extraction_target, speed=self.extraction_speed)
        self.until(
            lambda: self.bay_state == 'GRASPED',
            self.grasp_timeout,
            'HDD grasp was lost during extraction')
        self.state('EXTRACTED')
        self.place_on_deck(grasp)

    def place_on_deck(self, grasp):
        if len(self.placement_xyz_base) != 3:
            raise RuntimeError('placement_xyz_base must contain three values')
        self.state('PLAN_PLACEMENT')
        placement = self.motion.rotate_tcp(grasp, self.placement_roll, 'x')
        target = PointStamped()
        target.header.frame_id = 'base_link'
        target.point.x, target.point.y, target.point.z = map(float, self.placement_xyz_base)
        try:
            # The grasp orientation is already in FRAME; only the deck point
            # is specified relative to base_link.
            placement.position = self.tf_buffer.transform(target, FRAME).point
        except TransformException as exc:
            raise RuntimeError(f'No TF from base_link to {FRAME}: {exc}') from exc

        approach = deepcopy(placement)
        approach.position.z += self.placement_approach_m
        self.motion.transit(approach)
        self.state('LOWER_TO_AMR_DECK')
        self.motion.straight(placement, speed=self.extraction_speed)

        self.state('RELEASE_HDD')
        self.finger_position = None
        self.jaw_to(self.gripper_open)
        self.until(
            lambda: self.bay_state == 'PLACED',
            self.grasp_timeout,
            'Gazebo did not confirm HDD PLACED')
        self.motion.placed(placement)
        self.state('PLACED')

        # Gazebo detaches at 21 mm, before the fingers have cleared the HDD.
        self.until(
            lambda: self.finger_position is not None
            and self.finger_position >= self.gripper_open - 0.001,
            self.grasp_timeout, 'Gripper did not finish opening after release')
        self.state('RETREAT')
        self.motion.straight(approach, speed=self.extraction_speed)
        self.state('COMPLETE')


def main(args=None):
    init_simulation(args)
    node = Grasp()
    try:
        node.run()
        rclpy.spin(node)
    except (Exception, KeyboardInterrupt) as exc:
        node.get_logger().error(f'HDD grasp failed: {exc}')
        if node.motion.active:
            future = node.motion.active.cancel_goal_async()
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
