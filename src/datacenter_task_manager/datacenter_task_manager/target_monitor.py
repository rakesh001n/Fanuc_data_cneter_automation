"""Small ROS 2 exercise for monitoring vision target freshness."""
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class TargetMonitor(Node):
    def __init__(self):
        super().__init__('target_monitor')
        self.last_seen = {'button': None, 'hdd': None}
        self.create_subscription(
            PoseStamped, '/targets/button',
            lambda msg: self.target_received('button', msg), 5)
        self.create_subscription(
            PoseStamped, '/targets/hdd',
            lambda msg: self.target_received('hdd', msg), 5)
        self.timer = self.create_timer(0.5, self.check_targets)

    def target_received(self, name, msg):
        self.last_seen[name] = time.monotonic()
        p = msg.pose.position
        self.get_logger().info(
            f'{name}: frame={msg.header.frame_id} '
            f'xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')

    def check_targets(self):
        now = time.monotonic()
        for name, stamp in self.last_seen.items():
            if stamp is None or now - stamp > 1.0:
                self.get_logger().warning(f'{name} target is stale')


def main():
    rclpy.init()
    node = TargetMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
