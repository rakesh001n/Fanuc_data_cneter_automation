"""Publish Roboflow object detections and an annotated ROS camera stream."""

import math
import os
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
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
        self.threshold = self.declare_parameter('confidence', 0.5).value
        fps = self.declare_parameter('max_fps', 2.0).value
        if not 0.0 <= self.threshold <= 1.0 or not math.isfinite(fps) or fps <= 0:
            raise ValueError('Set confidence between 0 and 1 and max_fps above zero')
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
        # Keep only the newest camera frame while a hosted request is in flight.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub = self.create_subscription(Image, '/bay/image_raw', self.on_image, qos)
        backend = f'local RF-DETR {weights}' if weights else f'Roboflow {model_id}'
        self.get_logger().info(f'{sub.topic_name} -> {backend} -> /bay/annotated (max {fps} fps)')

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
            detections, count = annotate(frame, msg.header, predictions, self.threshold)
        except (KeyError, TypeError, ValueError):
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
    rclpy.init(args=args)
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
