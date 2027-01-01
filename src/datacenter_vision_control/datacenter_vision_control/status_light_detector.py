"""Identify chassis and detect panel symbols in the same wrist-camera exposure."""

import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


COMPONENTS = ('Data', 'Health', 'Memory', 'PCIE', 'Power', 'Status-light-indication', 'Temp')
# Five physical server-panel indicators.  These coordinates are in the same
# marker-centred CAD plane as PANEL_MM and are used as a deterministic
# fallback when the detector misses a lamp.
SERVER_ROIS_MM = {
    'Temp': (13.4, 7.2),
    'Data': (13.4, 14.7),
    'Power': (13.5, 1.4),
    'Memory': (13.3, -7.7),
    'PCIE': (14.3, -15.1),
}
ROI_SIZE_MM = (5.5, 4.5)
# Envelope in mm relative to tag center: CAD +X right, CAD +Y up.
# Dell.xacro visual origins cancel joint translations; the panel STL extents
# span x ~10..28 mm and y ~-19..19 mm. Allow ~2 mm projection tolerance.
PANEL_MM = np.float32([[8, -21], [30, -21], [30, 21], [8, 21]])
# Bounds of power_1 (including power_thunder_1) and mem_1 in the same
# tag-centered CAD plane. The mesh centers are about 9 mm apart. The small
# margin accounts for rounding of the detected marker and prediction boxes.
POWER_MEMORY_MM = {
    'Power': (9.5, -1.8, 17.4, 4.7),
    'Memory': (10.3, -9.8, 16.4, -5.7),
}


def load_labels(path, first_class_id=1):
    if not path:
        if first_class_id == -1:
            return {}
        if first_class_id not in (0, 1):
            raise ValueError('first_class_id must be 0, 1 or -1 (unknown)')
        return dict(enumerate(COMPONENTS, start=first_class_id))
    labels = {int(k): v for k, v in json.loads(Path(path).expanduser().read_text()).items()}
    # Also accept existing explicit maps made before Health was added.
    valid_names = set(COMPONENTS)
    if (len(labels) != len(set(labels.values()))
            or set(labels.values()) not in (valid_names, valid_names - {'Health'})
            or not all(0 <= k < 8 for k in labels)):
        raise ValueError('class_map_path must map distinct output IDs to valid component names')
    return labels


def project_panel(corners, black_side_mm):
    half = black_side_mm / 2
    tag = np.float32([[-half, half], [half, half], [half, -half], [-half, -half]])
    transform = cv2.getPerspectiveTransform(tag, corners)
    points = np.vstack((PANEL_MM, [0, 0])).astype(np.float32)
    # Reject projections that cross the plane's vanishing line.
    denominators = points @ transform[2, :2] + transform[2, 2]
    if np.min(denominators) <= 1e-6:
        return None
    pixels = cv2.perspectiveTransform(points[None], transform)[0]
    if not np.isfinite(pixels).all() or not cv2.isContourConvex(pixels[:4]):
        return None
    return pixels[:4], pixels[4].tolist()


def project_roi(corners, black_side_mm, center_mm, size_mm, width, height):
    """Project one calibrated indicator rectangle into image pixels."""
    half = black_side_mm / 2
    tag = np.float32([[-half, half], [half, half], [half, -half], [-half, -half]])
    transform = cv2.getPerspectiveTransform(tag, np.asarray(corners, dtype=np.float32))
    x, y = center_mm
    sx, sy = size_mm
    points = np.float32([
        [x - sx / 2, y - sy / 2],
        [x + sx / 2, y - sy / 2],
        [x + sx / 2, y + sy / 2],
        [x - sx / 2, y + sy / 2],
    ])
    projected = cv2.perspectiveTransform(points[None], transform)[0]
    if not np.isfinite(projected).all():
        return None
    left = max(0, math.floor(float(projected[:, 0].min())))
    top = max(0, math.floor(float(projected[:, 1].min())))
    right = min(width, math.ceil(float(projected[:, 0].max())))
    bottom = min(height, math.ceil(float(projected[:, 1].max())))
    if right <= left or bottom <= top:
        return None
    return [left, top, right, bottom]


def calibrated_rois(corners, black_side_mm, width, height):
    """Return all five physical indicator ROIs for one visible server."""
    result = []
    for component, center in SERVER_ROIS_MM.items():
        bbox = project_roi(
            corners, black_side_mm, center, ROI_SIZE_MM, width, height)
        if bbox is None:
            continue
        left, top, right, bottom = bbox
        result.append(dict(
            class_id=-1,
            component=component,
            model_component='calibrated',
            confidence=None,  # No model prediction was made for this box.
            bbox=bbox,
            center=[(left + right) / 2, (top + bottom) / 2],
            width=right - left,
            height=bottom - top,
            color='UNKNOWN',
            health='unknown',
        ))
    return result


def identify(frame, detect, names, black_side_mm):
    corners_list, ids, _ = detect(frame)
    servers, panels = {}, {}
    if ids is None:
        return servers, panels
    ids = ids.flatten().tolist()
    for tag, raw in zip(ids, corners_list):
        if tag not in names or ids.count(tag) != 1:
            continue
        corners = np.asarray(raw, np.float32).reshape(4, 2)
        projected = project_panel(corners, black_side_mm)
        if projected is None:
            continue
        panel, center = projected
        name = names[tag]
        panels[name] = panel
        servers[name] = dict(server_id=name, aruco_id=tag, marker_center=center,
                             marker_corners=corners.tolist(), detections=[],
                             health_summary={'healthy': [], 'unhealthy': [], 'unknown': []})
    return servers, panels


def clipped_detection(box, score, label, labels, width, height):
    if not np.isfinite(box).all() or not math.isfinite(score):
        return None
    left, top, right, bottom = box
    if right <= left or bottom <= top:
        return None
    x1, y1 = max(0, math.floor(left)), max(0, math.floor(top))
    x2, y2 = min(width, math.ceil(right)), min(height, math.ceil(bottom))
    if x2 <= x1 or y2 <= y1:
        return None
    return dict(class_id=int(label), component=labels.get(int(label)), confidence=float(score),
                bbox=[x1, y1, x2, y2], center=[(x1+x2)/2, (y1+y2)/2],
                width=x2-x1, height=y2-y1)


def associate(detection, panels):
    x1, y1, x2, y2 = detection['bbox']
    box = np.float32([[x1, y1], [x2, y1], [x2, y2], [x1, y2]])
    candidates = []
    for name, panel in panels.items():
        if cv2.pointPolygonTest(panel, tuple(detection['center']), False) < 0:
            continue
        overlap, _ = cv2.intersectConvexConvex(box, panel)
        if overlap >= 0.5 * detection['width'] * detection['height']:
            candidates.append(name)
    return candidates[0] if len(candidates) == 1 else None


def resolve_panel_component(item, panel):
    """Check the model box against the physical layout before assigning color."""
    predicted = item['component']
    if predicted is None:
        return True  # Unmapped models report numeric IDs only.
    transform = cv2.getPerspectiveTransform(panel, PANEL_MM)
    left, top, right, bottom = item['bbox']
    points = np.float32([[item['center'], [left, top], [right, top],
                          [right, bottom], [left, bottom]]])
    local = cv2.perspectiveTransform(points, transform)[0]
    x, y = local[0]
    for name, (x1, y1, x2, y2) in POWER_MEMORY_MM.items():
        if x1 <= x <= x2 and y1 <= y <= y2:
            # A large box spanning multiple lamps cannot be used as a color ROI.
            if np.ptp(local[1:, 0]) > 10 or np.ptp(local[1:, 1]) > 8:
                return False
            item['model_component'] = predicted
            item['component'] = name
            return True
    return predicted not in POWER_MEMORY_MM


class StatusLightDetector(Node):
    def __init__(self):
        super().__init__('status_light_detector')
        config = json.loads((Path(get_package_share_directory('Dell_description')) /
                             'config/chassis_markers.json').read_text())
        self.names = {tag: name for name, tag in config['markers'].items()}
        self.black_side_mm = 1000 * (config['side_m'] - 2 * config['quiet_zone_m'])
        param = self.declare_parameter
        topic = param('camera_topic', '/bay/image_raw').value
        default_weights = Path(__file__).parent / 'models/weights_status_lights.pt'
        weights = Path(param('model_weights_path', str(default_weights))
                       .value).expanduser().resolve(strict=True)
        self.threshold = param('confidence_threshold', 0.5).value
        self.target = param('target_server_id', '').value
        dictionary = param('chassis_dictionary', config['dictionary']).value
        device = param('inference_device', 'auto').value
        self.labels = load_labels(param('class_map_path', '').value, param('first_class_id', 1).value)
        if not self.labels:
            self.get_logger().warning('No verified label map: set first_class_id to the trained ID for '
                                      'Data if using the supplied class order, or set class_map_path')
        if not 0 <= self.threshold <= 1 or (self.target and self.target not in self.names.values()):
            raise ValueError('Invalid confidence_threshold or target_server_id')
        if dictionary != config['dictionary']:
            raise ValueError(f'Chassis configuration requires {config["dictionary"]}')
        aruco = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detect = cv2.aruco.ArucoDetector(aruco).detectMarkers
        else:
            self.detect = lambda image: cv2.aruco.detectMarkers(image, aruco)

        from rfdetr import RFDETRSmall
        import torch
        if device not in ('auto', 'cpu', 'cuda'):
            raise ValueError('inference_device must be auto, cpu or cuda')
        if device == 'auto':
            device = 'cuda' if torch.cuda.is_available() else 'cpu'
        if device == 'cpu':
            torch.set_num_threads(min(4, torch.get_num_threads()))
        self.model = RFDETRSmall(pretrain_weights=str(weights), num_classes=7, device=device)
        self.bridge = CvBridge()
        self.annotated = self.create_publisher(Image, '/status_lights/annotated', 1)
        self.results = self.create_publisher(String, '/status_lights/detections', 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, topic, self.on_image, qos)

    def analyze_indicator_color(self, roi, component_name, server_id):
        """Original-resolution, unannotated uint8 BGR crop for an associated symbol."""
        # TODO: Implement your HSV filtering here.
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        print(f"Server: {server_id}, Component: {component_name}, HSV Shape: {hsv.shape}")
        print(hsv[0,0])
        
        #To detect green region in the ROI
        lower_green = np.array([35, 80, 50], dtype=np.uint8)
        upper_green = np.array([90, 255, 255], dtype=np.uint8)
        green_mask = cv2.inRange(hsv, lower_green, upper_green)
        green_pixels = cv2.countNonZero(green_mask)
        print(f"Green pixels of {component_name}: {green_pixels}")

        #To detect red region in the ROI
        lower_red1 = np.array([0, 70, 50], dtype=np.uint8)
        upper_red1 = np.array([10, 255, 255], dtype=np.uint8)
        lower_red2 = np.array([170, 70, 50], dtype=np.uint8)
        upper_red2 = np.array([179, 255, 255], dtype=np.uint8)
        red_mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        red_mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = cv2.bitwise_or(red_mask1, red_mask2)
        red_pixels = cv2.countNonZero(red_mask)
        print(f"Red pixels of {component_name}: {red_pixels}")

        #to calculate the number of pixels in the ROI
        total_pixels = roi.shape[0] * roi.shape[1]
        print(f"Total pixels of {component_name}: {total_pixels}")

        #to calculate the percentage of green and red pixels in the ROI
        green_percentage = (green_pixels / total_pixels) * 100
        red_percentage = (red_pixels / total_pixels) * 100
        print(f"Green percentage of {component_name}: {green_percentage:.2f}%")
        print(f"Red percentage of {component_name}: {red_percentage:.2f}%")

        #conditions to prevent false detection
        min_percentage = 5.0
        dominance_ratio = 2.0
        if green_percentage > min_percentage and green_percentage > dominance_ratio * red_percentage:
            detected_status_color = "GREEN"
            print(f"Status Light of {component_name} on Server {server_id} is GREEN")
        elif red_percentage > min_percentage and red_percentage > dominance_ratio * green_percentage:
            detected_status_color = "RED"
            print(f"Status Light of {component_name} on Server {server_id} is RED")
        else:
            print(f"Status Light of {component_name} on Server {server_id} is UNKNOWN")
            detected_status_color = "UNKNOWN"

        return detected_status_color




    def on_image(self, msg):
        stamp = msg.header.stamp
        report = dict(stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec),
                      frame_id=msg.header.frame_id, width=msg.width, height=msg.height,
                      servers=[], unassigned=[])
        try:
            original = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            overlay = original.copy()
            servers, panels = identify(original, self.detect, self.names, self.black_side_mm)
            for name, server in servers.items():
                pts = np.rint(server['marker_corners']).astype(np.int32)
                cv2.polylines(overlay, [pts], True, (0, 255, 0), 2)
                cv2.putText(overlay, f"{server['aruco_id']} {name}", tuple(pts[0]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
            rgb = cv2.cvtColor(original, cv2.COLOR_BGR2RGB)
            result = self.model.predict(rgb, threshold=self.threshold)
            for box, score, label in zip(result.xyxy, result.confidence, result.class_id):
                item = clipped_detection(box, score, label, self.labels, msg.width, msg.height)
                if item is None or (self.labels and item['component'] is None):
                    continue
                name = associate(item, panels)
                if self.target and name and self.target != name:
                    continue
                if name and not resolve_panel_component(item, panels[name]):
                    continue
                x1, y1, x2, y2 = item['bbox']
                component = item['component'] or f'ID {label}'
                if name:
                    roi = original[y1:y2, x1:x2]
                    observed = self.analyze_indicator_color(roi, component, name)
                    item['color'] = observed
                    item['health'] = {'RED': 'unhealthy', 'GREEN': 'healthy'}.get(observed, 'unknown')
                    servers[name]['detections'].append(item)
                else:
                    report['unassigned'].append(item)
                color = (255, 200, 0) if name else (0, 165, 255)
                cv2.rectangle(overlay, (x1, y1), (x2-1, y2-1), color, 1)
                cv2.circle(overlay, tuple(map(round, item['center'])), 2, color, -1)
                cv2.putText(overlay, f'{component} {score:.2f}', (x1, max(12, y1-2)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
            for name, server in servers.items():
                if self.target and name != self.target:
                    continue
                # Always publish the five physical panel ROIs.  Model boxes
                # remain useful for the annotated image, but must not make
                # the report depend on RF-DETR finding every small lamp.
                detected_regions = list(server['detections'])
                detected_components = {
                    item.get('component') for item in detected_regions
                    if item.get('component')
                }
                regions = calibrated_rois(
                    server['marker_corners'], self.black_side_mm,
                    msg.width, msg.height)
                regions = [
                    item for item in regions
                    if item['component'] not in detected_components
                ]
                for item in regions:
                    x1, y1, x2, y2 = item['bbox']
                    roi = original[y1:y2, x1:x2]
                    observed = self.analyze_indicator_color(
                        roi, item['component'], name)
                    item['color'] = observed
                    item['health'] = {
                        'RED': 'unhealthy', 'GREEN': 'healthy',
                    }.get(observed, 'unknown')
                    color = (255, 200, 0) if observed != 'UNKNOWN' else (160, 160, 160)
                    cv2.rectangle(overlay, (x1, y1), (x2 - 1, y2 - 1), color, 1)
                    cv2.putText(
                        overlay, item['component'], (x1, max(12, y1 - 2)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1)
                server['detections'] = detected_regions + regions
                states = {}
                for item in server['detections']:
                    component = item['component'] or f"ID {item['class_id']}"
                    states.setdefault(component, set()).add(item['health'])
                for component, observed_states in states.items():
                    health = next(iter(observed_states)) if len(observed_states) == 1 else 'unknown'
                    server['health_summary'][health].append(component)
                report['servers'].append(server)
            image = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
            image.header = msg.header
            self.annotated.publish(image)
        except (CvBridgeError, cv2.error, RuntimeError, ValueError) as exc:
            report.update(servers=[], unassigned=[], error=str(exc))
            self.get_logger().error(str(exc), throttle_duration_sec=5)
        self.results.publish(String(data=json.dumps(report)))


def main(args=None):
    init_simulation(args)
    node = None
    try:
        node = StatusLightDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
