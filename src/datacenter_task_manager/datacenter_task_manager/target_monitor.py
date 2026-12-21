"""Small ROS 2 exercise for monitoring vision target freshness."""
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from rclpy.node import Node


class TargetMonitor(Node):
    def __init__(self):
        super().__init__('target_monitor')
        self.last_seen = {'button': None, 'hdd': None}
        # TASK 2: Configure how long a target may go without an update.
        self.stale_after_s = self.declare_parameter('stale_after_s', 1.0).value
        self.create_subscription(
            PoseStamped, '/targets/button',
            lambda msg: self.target_received('button', msg), 5)
        self.create_subscription(
            PoseStamped, '/targets/hdd',
            lambda msg: self.target_received('hdd', msg), 5)
        # TASK 3: Publish one simple status string for both monitored targets.
        self.status_pub = self.create_publisher(String, '/targets/status', 10)
        self.timer = self.create_timer(0.5, self.check_targets)

    def target_received(self, name, msg):
        self.last_seen[name] = time.monotonic()
        p = msg.pose.position
        self.get_logger().info(
            f'{name}: frame={msg.header.frame_id} '
            f'xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')

    def check_targets(self):
        now = time.monotonic()
        statuses = []
        # TASK 2: Compare each timestamp against `stale_after_s`.
        # TASK 3: Publish one message such as `button=ok hdd=stale`.
        for name, stamp in self.last_seen.items():
            stale = stamp is None or now - stamp > self.stale_after_s
            if stale:
                self.get_logger().warning(f'{name} target is stale')
            statuses.append(f'{name}={"stale" if stale else "ok"}')

        self.status_pub.publish(String(data=' '.join(statuses)))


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
