#!/usr/bin/env python3
"""Stream the Gazebo bay camera into a Roboflow Workflow over WebRTC.

This is a perception-only diagnostic. It does not publish robot commands or
interact with MoveIt.
"""

import os
import threading
from typing import Any

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from inference_sdk import InferenceConfiguration, InferenceHTTPClient
from inference_sdk.webrtc import ManualSource, StreamConfig
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


API_URL = "https://serverless.roboflow.com"
WORKSPACE = "fanuc-data-center-automation"
WORKFLOW = (
    "fanuc-datacenter-automation-3-rfdetr-medium-t1-"
    "vfanuc-datacenter-automation-3-rfdetr-medium-t1-logic"
)
IMAGE_INPUT = "image"
IMAGE_TOPIC = "/bay/image_raw"
RESPONSE_TIMEOUT_SECONDS = 90.0


def compact_summary(value: Any) -> str:
    """Describe returned values without assuming a workflow schema."""
    if isinstance(value, dict):
        keys = sorted(str(key) for key in value)
        return f"dict(keys={keys})"
    if isinstance(value, list):
        if not value:
            return "list(len=0)"
        first = value[0]
        if isinstance(first, dict):
            return f"list(len={len(value)}, item_keys={sorted(str(key) for key in first)})"
        return f"list(len={len(value)}, item_type={type(first).__name__})"
    return f"{type(value).__name__}"


class BayImageSource(Node):
    """Convert ROS camera frames and feed them into a ManualSource."""

    def __init__(self, source: ManualSource):
        super().__init__("roboflow_bay_camera")
        self.bridge = CvBridge()
        self.source = source
        self.frames_seen = 0
        self.frames_sent = 0
        self.create_subscription(
            Image,
            IMAGE_TOPIC,
            self.image_callback,
            qos_profile_sensor_data,
        )

    def image_callback(self, message: Image) -> None:
        self.frames_seen += 1
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            self.source.send(frame)
            self.frames_sent += 1
        except CvBridgeError as error:
            self.get_logger().error(f"CvBridge conversion failed: {error}")
        except RuntimeError:
            # The WebRTC session may still be negotiating. The next camera
            # frame will be tried once ManualSource is ready.
            pass


def main() -> int:
    api_key = os.environ.get("INFERENCE_API_KEY")
    if not api_key:
        print(
            "INFERENCE_API_KEY is not set; refusing to read or print any key.\n"
            "Enter the rotated key only in your terminal with:\n"
            "  read -rsp 'Roboflow API key: ' INFERENCE_API_KEY; echo; export INFERENCE_API_KEY\n"
            "Then rerun:\n"
            "  python3 roboflow_wrist_camera.py"
        )
        return 2

    output_name = os.environ.get("ROBOFLOW_DATA_OUTPUT", "").strip()
    if not output_name:
        print(
            "Set ROBOFLOW_DATA_OUTPUT to the exact bounding-box output name "
            "from the Roboflow workflow editor."
        )
        return 2

    rclpy.init()
    node = None
    session = None
    executor = None
    ros_thread = None
    timeout_thread = None
    stopping = threading.Event()
    response_seen = threading.Event()
    missing_outputs = 0

    try:
        source = ManualSource()
        client = InferenceHTTPClient(
            api_url=API_URL,
            api_key=api_key,
        ).configure(InferenceConfiguration(api_key_transport="header"))
        session = client.webrtc.stream(
            source=source,
            workflow=WORKFLOW,
            workspace=WORKSPACE,
            image_input=IMAGE_INPUT,
            config=StreamConfig(
                data_output=[output_name],
                declared_fps=15.0,
                realtime_processing=True,
            ),
        )

        node = BayImageSource(source)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        @session.on_data
        def handle_workflow_output(data: Any, metadata: Any) -> None:
            """Wait for the selected detection output, even if its list is empty."""
            nonlocal missing_outputs
            if stopping.is_set():
                return
            if not isinstance(data, dict) or data.get(output_name) is None:
                missing_outputs += 1
                return

            frame_id = getattr(metadata, "frame_id", "unknown")
            keys = sorted(str(key) for key in data)
            print(f"Workflow response frame={frame_id} output_keys={keys}")
            print(f"  {output_name}: {compact_summary(data[output_name])}")
            detections = data[output_name]
            if isinstance(detections, dict):
                detections = detections.get("predictions")
            if not isinstance(detections, list) or not all(isinstance(item, dict) for item in detections):
                missing_outputs += 1
                return
            print(f"Detections: {len(detections)}")
            for item in detections:
                print(
                    f"{item.get('class')} confidence={item.get('confidence')} "
                    f"center=({item.get('x')}, {item.get('y')}) "
                    f"size=({item.get('width')}, {item.get('height')})"
                )
            response_seen.set()
            stopping.set()
            session.close()

        @session.on_error
        def handle_workflow_error(errors: Any, metadata: Any) -> None:
            frame_id = getattr(metadata, "frame_id", "unknown")
            print(f"Workflow frame error frame={frame_id}: {errors}")

        def spin_camera() -> None:
            try:
                while not stopping.is_set() and rclpy.ok():
                    executor.spin_once(timeout_sec=0.1)
            except ExternalShutdownException:
                pass

        ros_thread = threading.Thread(target=spin_camera, name="ros-camera")
        ros_thread.start()

        def stop_after_timeout() -> None:
            if not stopping.wait(RESPONSE_TIMEOUT_SECONDS):
                stopping.set()
                print(
                    f"No workflow output {output_name!r} after {RESPONSE_TIMEOUT_SECONDS:.0f}s; "
                    "closing the perception test."
                )
                session.close()

        timeout_thread = threading.Thread(target=stop_after_timeout, name="workflow-timeout")
        timeout_thread.start()
        print(f"Streaming {IMAGE_TOPIC} to Roboflow workflow over WebRTC...")
        session.run()
    except Exception as error:
        print(f"Roboflow WebRTC test failed: {error}")
        return 1
    finally:
        stopping.set()
        rclpy.try_shutdown()
        if ros_thread is not None and ros_thread.ident is not None:
            ros_thread.join()
        try:
            if session is not None:
                session.close()
        finally:
            if timeout_thread is not None and timeout_thread.ident is not None:
                timeout_thread.join()
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()

    print(
        f"Camera frames seen={node.frames_seen}, frames sent={node.frames_sent}, "
        f"missing_outputs={missing_outputs}, response_received={response_seen.is_set()}"
    )
    return 0 if response_seen.is_set() else 1


if __name__ == "__main__":
    raise SystemExit(main())
