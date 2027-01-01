"""Read-only HTTP view of inspection, HDD and robot telemetry. Use ROS system Python."""
import base64
from collections import OrderedDict, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import sys
from threading import Lock, Thread
import time

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Int32, String


STALE_SECONDS = 5


def capture_key(frame, sec, nsec, width, height):
    if (not isinstance(frame, str) or not frame or
            not all(type(n) is int for n in (sec, nsec, width, height)) or
            sec < 0 or not 0 <= nsec < 10**9 or width < 1 or height < 1):
        raise ValueError("Invalid capture header")
    return frame, sec, nsec, width, height


def server_readings(server):
    server_id, marker = server["server_id"], server["aruco_id"]
    if not isinstance(server_id, str) or type(marker) is not int:
        raise ValueError("Invalid server identity")
    readings = {}
    regions = []
    for item in server["detections"]:
        name = item.get("component") or f"Class {item['class_id']}"
        calibrated = item.get("model_component") == "calibrated"
        score = None if calibrated else item["confidence"]
        if not isinstance(name, str) or (not calibrated and (
                not isinstance(score, (float, int)) or not math.isfinite(score) or not 0 <= score <= 1)):
            raise ValueError("Invalid detection")
        value = item.get("color")
        color = value if value in ("RED", "GREEN") else "UNKNOWN"
        box = item.get("bbox")
        if isinstance(box, list) and len(box) == 4 and all(type(n) is int for n in box):
            regions.append({"component": name, "confidence": score, "color": color, "bbox": box})
        if name in readings:
            previous, confidence = readings[name]
            color = color if previous == color else "UNKNOWN"
            score = min(score, confidence) if score is not None and confidence is not None else None
        readings[name] = color, score
    return {"id": server_id, "marker": marker, "readings": readings, "regions": regions}


class Monitor(Node):
    def __init__(self):
        super().__init__("dashboard_readonly_monitor", start_parameter_services=False,
                         enable_rosout=False)
        self.lock = Lock()
        self.key = None
        self.received = 0
        self.servers = []
        self.error = None
        self.images = OrderedDict()
        self.rgb_images = OrderedDict()
        self.cv = CvBridge()
        self.bay_id = self.declare_parameter("bay_id", 1).value
        if type(self.bay_id) is not int or self.bay_id not in range(24):
            raise ValueError("bay_id must be a simulator bay ID from 0 through 23")
        self.samples = {}
        self.joint_history = deque(maxlen=301)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.events = deque(maxlen=60)
        self.bay_subscriptions = []
        self.watch_bay(self.bay_id)
        self.create_subscription(Int32, "/dashboard/hdd/selected_bay", self.select_bay,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for name, topic in (("task", "/hdd_task/state"), ("grasp", "/hdd_grasp/state")):
            self.create_subscription(String, topic, lambda msg, n=name: self.record(n, msg.data),
                                     qos_profile_sensor_data)
        self.create_subscription(Int32, "/targets/bay_marker_id",
                                 lambda msg: self.record("marker", msg.data), qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.joints, qos_profile_sensor_data)
        self.create_subscription(Image, "/bay/annotated", lambda msg: self.image(msg, "camera"),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "/bay/image_raw", lambda msg: self.image(msg, "rgb"),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "/bay/depth/image_raw", lambda msg: self.image(msg, "depth"),
                                 qos_profile_sensor_data)
        self.create_subscription(String, "/status_lights/detections", self.report, qos_profile_sensor_data)
        self.create_subscription(Image, "/status_lights/annotated", self.image, qos_profile_sensor_data)

    def select_bay(self, msg):
        if msg.data != self.bay_id and msg.data in range(24):
            self.watch_bay(msg.data)

    def watch_bay(self, bay):
        for sub in self.bay_subscriptions:
            self.destroy_subscription(sub)
        prefix = f"/bay/id_{bay}"
        with self.lock:
            self.bay_id = bay
            for name in ("bay", "contact", "force", "grasp", "marker", "camera"):
                self.samples.pop(name, None)
            self.events.clear()
        self.bay_subscriptions = [
            self.create_subscription(String, prefix + "/state", lambda m: self.record("bay", m.data), qos_profile_sensor_data),
            self.create_subscription(String, prefix + "/contact_status", lambda m: self.record("contact", m.data), qos_profile_sensor_data),
            self.create_subscription(WrenchStamped, prefix + "/press_force", self.force, qos_profile_sensor_data)]

    def report(self, message):
        try:
            report = json.loads(message.data)
            stamp = report["stamp"]
            key = capture_key(report["frame_id"], stamp["sec"], stamp["nanosec"],
                              report["width"], report["height"])
            servers = [server_readings(server) for server in report["servers"]]
            error = report.get("error")
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            key, servers, error = None, [], f"Invalid detector report: {exc}"
        with self.lock:
            # Re-delivery of the same capture must not extend its freshness.
            if key != self.key or key is None:
                self.received = time.monotonic()
            self.key, self.servers, self.error = key, servers, error

    def record(self, name, value, stamp=None):
        capture = None if stamp is None else stamp.sec * 10**9 + stamp.nanosec
        with self.lock:
            previous = self.samples.get(name)
            if previous and capture is not None and capture == previous[2]:
                return
            if name in ("bay", "task", "grasp") and (not previous or value != previous[0]):
                self.events.appendleft({"source": name, "value": value, "received": time.time()})
            self.samples[name] = value, time.monotonic(), capture

    def force(self, msg):
        value = msg.wrench.force.z
        self.record("force", value if math.isfinite(value) else None, msg.header.stamp)

    def joints(self, msg):
        values = {name: value for name, value in zip(msg.name, msg.position) if math.isfinite(value)}
        self.record("joints", values or None, msg.header.stamp)
        velocities = {name: v for name, v in zip(msg.name, msg.velocity) if math.isfinite(v)}
        self.record("velocities", velocities, msg.header.stamp)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        with self.lock:
            if self.joint_history and stamp < self.joint_history[-1]["t"]:
                self.joint_history.clear()
            if not self.joint_history or stamp - self.joint_history[-1]["t"] >= 0.099:
                self.joint_history.append({"t": stamp, **{
                    name: math.degrees(val) for name, val in values.items() if name.startswith("crx_J")
                }})
            while self.joint_history and stamp - self.joint_history[0]["t"] > 30:
                self.joint_history.popleft()

    def robot_snapshot(self):
        try:
            tf = self.tf.lookup_transform("base_link", "grasp_tcp", Time())
        except TransformException:
            pass  # Previous sample expires even if /clock pauses.
        else:
            p, q = tf.transform.translation, tf.transform.rotation
            roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y))
            pitch = math.asin(max(-1, min(1, 2*(q.w*q.y - q.z*q.x))))
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            self.record("tcp", [1000*p.x, 1000*p.y, 1000*p.z, *map(math.degrees, (roll, pitch, yaw))],
                        tf.header.stamp)
        telemetry = self.telemetry(robot_only=True)
        return {"state": "live", "telemetry": telemetry}

    def image(self, message, source="status"):
        try:
            stamp = message.header.stamp
            key = capture_key(message.header.frame_id, stamp.sec, stamp.nanosec,
                              message.width, message.height)
            if source == "depth":
                if message.encoding not in ("32FC1", "16UC1"):
                    return
                depth = self.cv.imgmsg_to_cv2(message).astype(np.float32)
                if message.encoding == "16UC1":
                    depth *= 0.001  # millimetres to metres
                valid = np.isfinite(depth) & (depth > 0)
                pixels = np.zeros(depth.shape, np.uint8)
                pixels[valid] = 255 - (np.clip(depth[valid], 0.05, 3) - 0.05) * (254 / 2.95)
            else:
                pixels = self.cv.imgmsg_to_cv2(message, desired_encoding="bgr8")
            ok, jpeg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                return
        except (ValueError, CvBridgeError, cv2.error):
            return
        encoded = base64.b64encode(jpeg).decode("ascii")
        if source != "status":
            self.record(source, encoded, stamp)
        if source not in ("status", "rgb"):
            return
        with self.lock:
            cache = self.rgb_images if source == "rgb" else self.images
            cache[key] = time.monotonic(), encoded
            cache.move_to_end(key)
            # Allow RGB to arrive before inference finishes at 30 camera frames/s.
            while len(cache) > (150 if source == "rgb" else 8):
                cache.popitem(last=False)

    def telemetry(self, robot_only=False):
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds
        streams = {}
        with self.lock:
            for name, (value, received, capture) in self.samples.items():
                if robot_only and name not in ("joints", "velocities", "tcp", "bay", "force", "contact"):
                    continue
                age = now - received
                fresh = age <= STALE_SECONDS and (
                    capture is None or -0.1 <= (ros_now - capture) / 1e9 <= STALE_SECONDS)
                streams[name] = {"state": "live" if fresh else "stale", "age": round(age, 2),
                                 "value": value if fresh else None}
                if capture is not None:
                    streams[name]["capture"] = f"{capture // 10**9}.{capture % 10**9:09}"
            result = {"bayId": self.bay_id, "streams": streams, "events": list(self.events)}
            if robot_only:
                result["history"] = list(self.joint_history)
            return result

    def inspection(self):
        with self.lock:
            if self.error:
                return {"state": "error", "detail": self.error}
            if self.key is None:
                return {"state": "waiting"}
            frame, sec, ns, width, height = self.key
            now = time.monotonic()
            age = now - self.received
            capture_age = (self.get_clock().now().nanoseconds - (sec * 10**9 + ns)) / 1e9
            stale = age > STALE_SECONDS or not -0.1 <= capture_age <= STALE_SECONDS
            snapshot = {
                "state": "stale" if stale else "live",
                "capture": f"{sec}.{ns:09}", "frame": frame, "width": width, "height": height,
                "age": round(age, 2), "servers": [] if stale else self.servers,
                "jpeg": None,
            }
            for field, cache in (("jpeg", self.images), ("matchedRgb", self.rgb_images)):
                image = cache.get(self.key)
                if not stale and image and now - image[0] <= STALE_SECONDS:
                    snapshot[field] = image[1]
            return snapshot

    def snapshot(self):
        return {**self.inspection(), "telemetry": self.telemetry()}


def main():
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true", "--", *sys.argv[1:]])
    node = Monitor()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/monitor-api/status":
                snapshot = node.snapshot()
            elif self.path == "/monitor-api/robot":
                snapshot = node.robot_snapshot()
            else:
                self.send_error(404)
                return
            payload = json.dumps(snapshot, allow_nan=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                # The browser can abort a timed-out poll while an image-sized
                # read-only snapshot is being serialized or sent. The client
                # has disconnected; no ROS state or job is affected.
                return

        def log_message(self, *_):
            pass

    try:
        port = node.declare_parameter("http_port", 8765).value
        with ThreadingHTTPServer(("127.0.0.1", port), Handler) as http:
            Thread(target=http.serve_forever, daemon=True).start()
            try:
                print(f"Read-only ROS monitor: http://127.0.0.1:{port}/monitor-api/status", flush=True)
                rclpy.spin(node)
            finally:
                http.shutdown()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
