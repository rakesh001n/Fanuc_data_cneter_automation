"""One-shot camera inspection pose from a status detector report and wrist TF."""
from collections import deque
import json
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Pose
import numpy as np
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .motion import Motion


def marker_pose(corners, side, info):
    """Optical <- marker; the printed face has +Z pointing toward the viewer."""
    h = side / 2
    square = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    pixels = np.asarray(corners, dtype=float).reshape(4, 2)
    k = np.asarray(info.k).reshape(3, 3)
    if k[0, 0] <= 0 or k[1, 1] <= 0 or info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
        raise ValueError('Unsupported or uncalibrated wrist camera')
    ok, rvec, tvec = cv2.solvePnP(square, pixels, k, np.array(info.d), flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('Marker pose unavailable')
    pose = np.eye(4)
    pose[:3, :3] = cv2.Rodrigues(rvec)[0]
    pose[:3, 3] = tvec.ravel()
    reprojected = cv2.projectPoints(square, rvec, tvec, k, np.array(info.d))[0].reshape(4, 2)
    if (not np.isfinite(pose).all() or pose[2, 3] <= 0
            or np.dot(pose[:3, 2], pose[:3, 3]) >= 0
            or np.max(np.linalg.norm(reprojected - pixels, axis=1)) > 2):
        raise ValueError('Unreliable marker pose')
    return pose


def desired_camera(standoff):
    # Marker <- optical: +Z optical looks back at the tag, +Y optical down.
    pose = np.diag([1., -1., -1., 1.])
    pose[2, 3] = standoff
    return pose


def matrix(tf):
    result = np.eye(4)
    q, p = tf.rotation, tf.translation
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [p.x, p.y, p.z]
    return result


class StatusInspection(Node):
    def __init__(self):
        super().__init__('status_inspection')
        config = json.loads((Path(get_package_share_directory('Dell_description')) /
                             'config/chassis_markers.json').read_text())
        self.server = self.param('target_server_id', 'rack_3_server_2')
        self.tag = config['markers'][self.server]
        self.side = config['side_m'] - 2 * config['quiet_zone_m']
        self.execute = self.param('execute', False)
        self.motion = Motion(self, default_frame='crx_base_link')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.infos = deque(maxlen=180)
        self.report = None
        self.create_subscription(CameraInfo, '/bay/camera_info', self.infos.append, qos_profile_sensor_data)
        self.create_subscription(String, '/status_lights/detections', self.on_report, 1)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def on_report(self, msg):
        self.report = json.loads(msg.data)

    def until(self, ready, seconds, reason):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            if ready():
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise TimeoutError(reason)

    def result(self, future):
        self.until(future.done, 120, 'MoveIt response timeout')
        return future.result()

    def observation(self, after):
        report = self.report
        if not report:
            return None
        stamp = Time(seconds=report['stamp']['sec'], nanoseconds=report['stamp']['nanosec'])
        age = self.get_clock().now().nanoseconds - stamp.nanoseconds
        if stamp.nanoseconds <= after or not 0 <= age <= 2e9:
            return None
        server = next((s for s in report['servers']
                       if s['server_id'] == self.server and s['aruco_id'] == self.tag), None)
        if not server:
            return None
        for info in reversed(self.infos):
            if (info.header.frame_id == report['frame_id'] and info.width == report['width']
                    and info.height == report['height']
                    and Time.from_msg(info.header.stamp).nanoseconds == stamp.nanoseconds):
                optical = info.header.frame_id
                try:
                    marker = marker_pose(server['marker_corners'], self.side, info)
                    base = self.tf.lookup_transform(self.motion.frame, optical, stamp)
                    tcp = self.tf.lookup_transform(optical, self.motion.link, stamp)
                except (ValueError, cv2.error, TransformException) as exc:
                    self.get_logger().warn(str(exc), throttle_duration_sec=5.)
                    return None
                return marker, matrix(base.transform), matrix(tcp.transform)
        return None

    def measure(self, after):
        data = []

        def ready():
            observation = self.observation(after)
            if observation is not None:
                data.append(observation)
            return bool(data)

        self.until(ready, 30, f'No fresh calibrated observation and TF for {self.server} ({self.tag})')
        return data[0]

    def run(self):
        self.until(self.motion.plan.server_is_ready, 30, 'MoveIt /move_action unavailable')
        self.until(self.motion.ik.service_is_ready, 30, 'MoveIt /compute_ik unavailable')
        marker, base, tcp = self.measure(0)
        desired = desired_camera(0.250)
        target = base @ marker @ desired @ tcp
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = target[:3, 3].tolist()
        q = pose.orientation
        q.x, q.y, q.z, q.w = Rotation.from_matrix(target[:3, :3]).as_quat().tolist()
        self.motion.transit(pose, plan_only=not self.execute)
        if not self.execute:
            self.get_logger().info(f'Planned 250 mm camera inspection of {self.server}; no motion executed')
            return
        marker, _, _ = self.measure(self.get_clock().now().nanoseconds)
        actual = np.linalg.inv(marker)
        error = np.linalg.norm(actual[:3, 3] - desired[:3, 3])
        angle = np.degrees(np.arccos(np.clip(-actual[2, 2], -1, 1)))
        self.get_logger().info(f'Measured camera offset in marker frame (m): {actual[:3, 3]}; '
                               f'facing error: {angle:.1f} deg')
        if error > 0.015 or angle > 5:
            raise RuntimeError('Inspection alignment outside 15 mm / 5 degree tolerance')

        # TODO: Build the inspection report here, after alignment has passed.
        # 1. Save the current ROS time. Use self.until() to wait for self.report
        #    to contain a frame captured AFTER that time, not the alignment frame.
        # 2. In that report's servers list, find the entry whose server_id equals
        #    self.server and whose aruco_id equals self.tag. If the wait times
        #    out, report "inconclusive" instead of using an older frame.
        # 3. Log and return the server ID, marker ID, capture stamp and readings.
        #    Red means a fault was observed; a missing light is "not observed".
        #    Check: with Power set red on rack_3_server_2, the result should
        #    identify marker 209 and Power RED from the new frame.
        cur_time = self.until()
        


def main(args=None):
    init_simulation(args)
    node = StatusInspection()
    try:
        node.run()
    finally:
        if node.motion.active is not None and node.motion.active.accepted:
            node.motion.active.cancel_goal_async()
            rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.try_shutdown()
