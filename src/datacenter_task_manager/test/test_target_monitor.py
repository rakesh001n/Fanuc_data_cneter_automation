
import rclpy
from geometry_msgs.msg import PoseStamped
from datacenter_task_manager.target_monitor import TargetMonitor


def test_target_monitor():
    rclpy.init()
    node = TargetMonitor()
    try:
        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.pose.position.x = 1.0
        msg.pose.position.y = 2.0
        msg.pose.position.z = 3.0
        node.target_received('button', msg)
        assert node.last_seen['button'] is not None
    finally:
        node.destroy_node()
        rclpy.shutdown()
