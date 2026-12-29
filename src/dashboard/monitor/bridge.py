"""Read-only HTTP view of the status detector. Start with the ROS system Python."""
import base64
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from threading import Lock, Thread
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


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
    for item in server["detections"]:
        name = item.get("component") or f"Class {item['class_id']}"
        score = item["confidence"]
        if not isinstance(name, str) or not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError("Invalid detection")
        value = item.get("color")
        color = value if value in ("RED", "GREEN") else "UNKNOWN"
        if name in readings:
            previous, confidence = readings[name]
            color = color if previous == color else "UNKNOWN"
            score = min(score, confidence)
        readings[name] = color, score
    return {"id": server_id, "marker": marker, "readings": readings}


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
        self.cv = CvBridge()
        self.create_subscription(String, "/status_lights/detections", self.report, qos_profile_sensor_data)
        self.create_subscription(Image, "/status_lights/annotated", self.image, qos_profile_sensor_data)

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

    def image(self, message):
        try:
            stamp = message.header.stamp
            key = capture_key(message.header.frame_id, stamp.sec, stamp.nanosec,
                              message.width, message.height)
            pixels = self.cv.imgmsg_to_cv2(message, desired_encoding="bgr8")
            ok, jpeg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                return
        except (ValueError, CvBridgeError, cv2.error):
            return
        with self.lock:
            self.images[key] = time.monotonic(), jpeg.tobytes()
            self.images.move_to_end(key)
            while len(self.images) > 8:
                self.images.popitem(last=False)

    def snapshot(self):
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
            image = self.images.get(self.key)
            snapshot = {
                "state": "stale" if stale else "live",
                "capture": f"{sec}.{ns:09}", "frame": frame, "width": width, "height": height,
                "age": round(age, 2), "servers": [] if stale else self.servers,
                "jpeg": None,
            }
            if not stale and image and now - image[0] <= STALE_SECONDS:
                snapshot["jpeg"] = base64.b64encode(image[1]).decode("ascii")
            return snapshot


def main():
    rclpy.init()
    node = Monitor()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != "/monitor-api/status":
                self.send_error(404)
                return
            payload = json.dumps(node.snapshot(), allow_nan=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, *_):
            pass

    try:
        with ThreadingHTTPServer(("127.0.0.1", 8765), Handler) as http:
            Thread(target=http.serve_forever, daemon=True).start()
            try:
                print("Read-only detector monitor: http://127.0.0.1:8765/monitor-api/status", flush=True)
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
