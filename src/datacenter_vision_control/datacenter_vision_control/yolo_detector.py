"""Publish Roboflow object detections and an annotated ROS camera stream."""

import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, Int32
from .target_selection import (
    ARUCO_DICTIONARY,
    find_aruco_center,
    select_hdd_btn,
    validate_bay_id,
)
try:
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
except ModuleNotFoundError as exc:
    if exc.name != 'vision_msgs':
        raise
    Detection2DArray = None


# Roboflow project labels and display colors (OpenCV uses BGR).
CLASS_NAMES = {1: 'HDD', 2: 'HDD_BTN'}
CLASS_COLORS = {'HDD': (237, 149, 100), 'HDD_BTN': (0, 255, 204)}
def annotate(frame, header, predictions, threshold):
    height, width = frame.shape[:2]
    result = Detection2DArray(header=header) if Detection2DArray else None
    count = 0
    for item in predictions:
        label = item['class']
        score = float(item['confidence'])
        if not threshold <= score <= 1.0:
            continue
        x, y, w, h = (float(item[k]) for k in ('x', 'y', 'width', 'height'))
        if not all(math.isfinite(v) for v in (x, y, w, h)):
            continue
        left, right = max(0.0, x - w / 2), min(float(width), x + w / 2)
        top, bottom = max(0.0, y - h / 2), min(float(height), y + h / 2)
        if left >= right or top >= bottom:
            continue

        count += 1
        if result is not None:
            detection = Detection2D(header=header)
            box = detection.bbox
            box.center.position.x = (left + right) / 2
            box.center.position.y = (top + bottom) / 2
            box.size_x, box.size_y = right - left, bottom - top
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = label
            hypothesis.hypothesis.score = score
            detection.results.append(hypothesis)
            result.detections.append(detection)

        color = CLASS_COLORS.get(label, (0, 255, 0))
        cv2.rectangle(frame, (int(left), int(top)),
                      (math.ceil(right) - 1, math.ceil(bottom) - 1), color, 2)
        center = (round(x), round(y))
        cv2.circle(frame, center, 5, color, -1)
        cv2.putText(frame, f'({center[0]}, {center[1]})',
                    (center[0] + 7, center[1] - 7),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        cv2.putText(frame, f'{label} {score:.0%}', (int(left), max(16, int(top) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    cv2.putText(frame, f'Detections: {count}', (8, height - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
    return result, count


class LocalRFDETR:
    def __init__(self, weights):
        from rfdetr import RFDETRMedium
        import torch

        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        if device == 'cpu':
            torch.set_num_threads(min(4, torch.get_num_threads()))
        self.model = RFDETRMedium(pretrain_weights=str(weights), num_classes=2, device=device)

    def predict(self, frame, threshold):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self.model.predict(rgb, threshold=threshold)
        predictions = []
        for box, score, class_id in zip(result.xyxy, result.confidence, result.class_id):
            left, top, right, bottom = box
            predictions.append({
                'class': CLASS_NAMES.get(int(class_id), f'ID {class_id}'),
                'confidence': float(score),
                'x': (left + right) / 2, 'y': (top + bottom) / 2,
                'width': right - left, 'height': bottom - top,
            })
        return predictions


class BayDetector(Node):
    def __init__(self, api_key, model_id, weights=None):
        super().__init__('bay_yolo_detector')
        self.model_id = model_id
        self.bay_id = validate_bay_id(self.declare_parameter('bay_id', 6).value)
        self.threshold = self.declare_parameter('confidence', 0.5).value
        fps = self.declare_parameter('max_fps', 2.0).value
        self.max_left_distance_px = float(self.declare_parameter('max_left_distance_px', 100.0).value)
        self.vertical_tolerance_px = float(self.declare_parameter('vertical_tolerance_px', 15.0).value)
        if not 0.0 <= self.threshold <= 1.0 or not math.isfinite(fps) or fps <= 0:
            raise ValueError('Set confidence between 0 and 1 and max_fps above zero')
        if (not math.isfinite(self.max_left_distance_px) or self.max_left_distance_px <= 0
                or not math.isfinite(self.vertical_tolerance_px) or self.vertical_tolerance_px < 0):
            raise ValueError('Set max_left_distance_px above zero and vertical_tolerance_px non-negative')
        self.interval = 1.0 / fps
        self.next_request = 0.0
        self.bridge = CvBridge()
        self.local = None
        if weights:
            self.local = LocalRFDETR(weights)
        else:
            from inference_sdk import InferenceConfiguration, InferenceHTTPClient
            self.client = InferenceHTTPClient(
                api_url='https://serverless.roboflow.com', api_key=api_key,
            ).configure(InferenceConfiguration(
                api_key_transport='header', confidence_threshold=self.threshold,
            ))
        self.boxes = None
        if Detection2DArray:
            self.boxes = self.create_publisher(Detection2DArray, '/detections', 1)
        else:
            self.get_logger().warning('Image-only mode. Install ros-humble-vision-msgs for /detections.')
        self.overlay = self.create_publisher(Image, '/bay/annotated', 1)
        self.hdd_btn_center_pub = self.create_publisher(
            PointStamped, '/hdd_btn_center', 1)
        self.face_corners_pub = self.create_publisher(PolygonStamped, '/hdd_face_pixels', 1)
        self.selected_center = self.create_publisher(PointStamped, f'/bay/id_{self.bay_id}/center', 1)
        self.selected_face = self.create_publisher(PolygonStamped, f'/bay/id_{self.bay_id}/pixels', 1)
        if self.declare_parameter('selectable_bays', False).value:
            self.create_subscription(Int32, '/dashboard/hdd/selected_bay', self.select_bay,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Compatibility alias for tools expecting the bay-oriented topic name.
        self.hdd_bay_center_pub = self.create_publisher(
            Float32MultiArray, '/hdd_bay_center', 1)
        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICTIONARY)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            self.aruco_parameters = cv2.aruco.DetectorParameters()
        else:
            self.aruco_parameters = cv2.aruco.DetectorParameters_create()
        self.aruco_detector = (cv2.aruco.ArucoDetector(self.aruco_dictionary, self.aruco_parameters)
                               if hasattr(cv2.aruco, 'ArucoDetector') else None)
        # Keep only the newest camera frame while a hosted request is in flight.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub = self.create_subscription(Image, '/bay/image_raw', self.on_image, qos)
        backend = f'local RF-DETR {weights}' if weights else f'Roboflow {model_id}'
        self.get_logger().info(f'{sub.topic_name} -> {backend} -> /bay/annotated (max {fps} fps)')

    def select_bay(self, msg):
        if msg.data == self.bay_id or msg.data not in range(24):
            return
        self.destroy_publisher(self.selected_center)
        self.destroy_publisher(self.selected_face)
        self.bay_id = msg.data
        prefix = f'/bay/id_{self.bay_id}'
        self.selected_center = self.create_publisher(PointStamped, prefix + '/center', 1)
        self.selected_face = self.create_publisher(PolygonStamped, prefix + '/pixels', 1)

    def get_aruco_center(self, frame, bay_id):
        """Find exactly one requested marker and return its centre and corners."""
        return find_aruco_center(frame, bay_id, self.aruco_detector,
                                 self.aruco_dictionary, self.aruco_parameters)

    def select_hdd_btn(self, aruco_center, predictions, width, height):
        return select_hdd_btn(
            aruco_center, predictions, width, height, self.threshold,
            self.max_left_distance_px, self.vertical_tolerance_px)

    def publish_hdd_btn_center(self, center, header):
        """Publish RGB pixel coordinates (u, v, unused z=0) at image capture time."""
        if center is None:
            return
        u, v = map(float, center)
        message = PointStamped(header=header)
        message.point.x = u
        message.point.y = v
        self.hdd_btn_center_pub.publish(message)
        self.selected_center.publish(message)
        self.hdd_bay_center_pub.publish(Float32MultiArray(data=[u, v]))

    def annotate_target(self, frame, marker, center):
        if marker is None:
            return
        (ax, ay), corners = marker
        height, width = frame.shape[:2]
        points = np.rint(corners).astype(int).reshape(-1, 1, 2)
        cv2.polylines(frame, [points], True, (0, 255, 0), 2)
        cv2.circle(frame, (round(ax), round(ay)), 5, (0, 255, 0), -1)
        cv2.putText(frame, f'ArUco {self.bay_id}', (round(ax) + 6, round(ay) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2, cv2.LINE_AA)
        left = max(0, int(math.floor(ax - self.max_left_distance_px)))
        right = min(width - 1, int(math.ceil(ax)))
        top = max(0, int(math.floor(ay - self.vertical_tolerance_px)))
        bottom = min(height - 1, int(math.ceil(ay + self.vertical_tolerance_px)))
        cv2.rectangle(frame, (left, top), (right, bottom), (255, 0, 0), 1)
        cv2.putText(frame, f'Bay {self.bay_id}', (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 255), 2, cv2.LINE_AA)
        if center is not None:
            cx, cy = center
            cv2.line(frame, (round(ax), round(ay)), (round(cx), round(cy)),
                     (0, 255, 255), 2)
            cv2.circle(frame, (round(cx), round(cy)), 6, (0, 0, 255), -1)
            cv2.putText(frame, f'HDD_BTN ({cx:.1f}, {cy:.1f})',
                        (round(cx) + 7, round(cy) - 7), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 255), 2, cv2.LINE_AA)

    def on_image(self, msg):
        now = time.monotonic()
        if now < self.next_request:
            return
        self.next_request = now + self.interval
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()
        except CvBridgeError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        try:
            if self.local:
                predictions = self.local.predict(frame, self.threshold)
            else:
                predictions = self.client.infer(frame, model_id=self.model_id)['predictions']
        except Exception as exc:
            # SDK errors may contain request credentials. Log only the error type.
            reason = str(exc) if self.local else 'check model ID, API key and network'
            self.get_logger().error(f'Inference {type(exc).__name__}: {reason}',
                                    throttle_duration_sec=5.0)
            self.next_request = time.monotonic() + max(5.0, self.interval)
            return
        try:
            marker = self.get_aruco_center(frame, self.bay_id)
            detections, count = annotate(frame, msg.header, predictions, self.threshold)
            center = self.select_hdd_btn(
                marker[0] if marker is not None else None, predictions,
                frame.shape[1], frame.shape[0])
            self.annotate_target(frame, marker, center)
            self.publish_hdd_btn_center(center, msg.header)
            if center is not None:
                face = PolygonStamped(header=msg.header)
                face.polygon.points = [Point32(x=float(u), y=float(v)) for u, v in marker[1]]
                self.face_corners_pub.publish(face)
                self.selected_face.publish(face)
            for item in predictions:
                self.get_logger().info(
                    f'Center point: x={float(item["x"]):.2f}, '
                    f'y={float(item["y"]):.2f}', throttle_duration_sec=5.0)
        except (KeyError, TypeError, ValueError, cv2.error):
            self.get_logger().error('Expected object detection predictions with pixel boxes',
                                    throttle_duration_sec=5.0)
            return
        image = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image.header = msg.header
        if self.boxes is not None:
            self.boxes.publish(detections)
        self.overlay.publish(image)
        self.get_logger().info(f'Detections: {count}', throttle_duration_sec=3.0)


def main(args=None):
    api_key = os.getenv('INFERENCE_API_KEY')
    model_id = os.getenv('ROBOFLOW_MODEL_ID', '').strip()
    weights = os.getenv('RFDETR_WEIGHTS', '').strip()
    if weights:
        weights = Path(weights).expanduser().resolve(strict=True)
        os.environ['TORCH_FORCE_WEIGHTS_ONLY_LOAD'] = '1'
    elif not api_key or not model_id:
        raise SystemExit('Set RFDETR_WEIGHTS for local inference or INFERENCE_API_KEY and ROBOFLOW_MODEL_ID for hosted inference')
    init_simulation(args)
    node = None
    try:
        node = BayDetector(api_key, model_id, weights)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
