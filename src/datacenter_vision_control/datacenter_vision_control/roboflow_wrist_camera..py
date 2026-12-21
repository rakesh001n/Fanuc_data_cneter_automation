import os
from threading import Thread

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from inference_sdk import InferenceHTTPClient
from inference_sdk.webrtc import ManualSource, StreamConfig, VideoMetadata
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


WORKSPACE = "fanuc-data-center-automation"
WORKFLOW = (
    "fanuc-datacenter-automation-3-rfdetr-medium-t1-"
    "vfanuc-datacenter-automation-3-rfdetr-medium-t1-logic"
)


def main():
    api_key = os.environ.get("INFERENCE_API_KEY")
    if not api_key:
        raise SystemExit("Set INFERENCE_API_KEY before running this script.")

    client = InferenceHTTPClient.init(
        api_url="https://serverless.roboflow.com",
        api_key=api_key,
    )
    source = ManualSource()
    output_name = 'fanuc-datacenter-automation-3'

    config = StreamConfig(
        data_output=[output_name] if output_name else [],
        processing_timeout=3600,
        requested_plan="webrtc-gpu-medium",
        requested_region="us",
    )
    session = client.webrtc.stream(
        source=source,
        workflow=WORKFLOW,
        workspace=WORKSPACE,
        image_input="image",
        config=config,
    )

    @session.on_data()
    def on_data(data: dict, metadata: VideoMetadata):
        print(f"Frame {metadata.frame_id}: outputs={list(data)}", flush=True)

    rclpy.init()
    node = rclpy.create_node("roboflow_wrist_camera")
    bridge = CvBridge()

    def send_ros_frame(msg):
        try:
            frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            node.get_logger().warning(f"Could not convert camera frame: {exc}")
            return

        try:
            source.send(frame)
        except RuntimeError:
            # ROS frames can arrive while WebRTC is connecting.
            return

    subscription = node.create_subscription(
        Image, "/bay/image_raw", send_ros_frame, qos_profile_sensor_data
    )

    ros_thread = Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    try:
        session.run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        ros_thread.join()
        node.destroy_subscription(subscription)
        node.destroy_node()
        session.close()


if __name__ == "__main__":
    main()