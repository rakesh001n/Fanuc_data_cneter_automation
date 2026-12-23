"""Console entry point for the existing VisionCoord ROS node. """

import rclpy
from rclpy.executors import ExternalShutdownException

from .vision_coord import VisionCoord


def main(args=None):
    rclpy.init(args=args)
    node = VisionCoord()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
