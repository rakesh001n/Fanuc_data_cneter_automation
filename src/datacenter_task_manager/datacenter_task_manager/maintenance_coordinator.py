"""Move the parked robot to its saved survey pose before marker acquisition."""
import math
import json
import time
from pathlib import Path
from xml.etree import ElementTree

import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import GetEntityState
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .motion import Motion
from .rack_scene import load_rack, verify_rack


def perception_joints(srdf):
    state = ElementTree.fromstring(srdf).find(
        "./group_state[@group='arm'][@name='perception_pose']")
    if state is None:
        raise ValueError('No arm/perception_pose in the running MoveIt configuration')
    joints = {j.attrib['name']: float(j.attrib['value']) for j in state.findall('joint')}
    expected = {f'crx_J{i}' for i in range(1, 7)}
    if joints.keys() != expected or not all(map(math.isfinite, joints.values())):
        raise ValueError('perception_pose must specify all six CRX joint angles')
    return joints


class MaintenanceCoordinator(Node):
    def __init__(self, *, parameter_overrides=None, cancel_requested=lambda: False):
        super().__init__('maintenance_coordinator', parameter_overrides=parameter_overrides)
        self.cancel_requested = cancel_requested
        self.motion = Motion(self)
        self.parameters_client = self.create_client(GetParameters, '/move_group/get_parameters')
        self.controller = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.joints = None
        self.execute = self.param('execute', False)
        self.motion_timeout = self.param('motion_timeout_s', 300.0)
        self.server = self.param('target_server_id', 'rack_3_server_2')
        markers = Path(get_package_share_directory('Dell_description')) / 'config/chassis_markers.json'
        self.marker = json.loads(markers.read_text())['markers'][self.server]
        self.sim_state = self.create_client(GetEntityState, '/maintenance_sim/get_entity_state')
        self.scene_query = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def on_joints(self, msg):
        self.joints = msg

    def until(self, ready, seconds, reason):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and not ready():
            if self.cancel_requested():
                raise RuntimeError('Inspection stopped')
            if time.monotonic() >= deadline:
                raise TimeoutError(reason)
            rclpy.spin_once(self, timeout_sec=0.1)
        if not rclpy.ok():
            raise RuntimeError('ROS shut down during survey motion')

    def result(self, future):
        self.until(future.done, self.motion_timeout, 'Survey service or motion response timed out')
        return future.result()

    def has_feedback(self, target, after_ns, *, at_goal=False):
        if self.joints is None:
            return False
        stamp = Time.from_msg(self.joints.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        if stamp <= after_ns or not 0 <= age <= 1_000_000_000:
            return False
        measured = dict(zip(self.joints.name, self.joints.position))
        return all(math.isfinite(measured.get(name, math.nan))
                   and (not at_goal or abs(measured[name] - angle) <= 0.01)
                   for name, angle in target.items())

    def check_parking(self):
        # The saved scene is in the robot's fixed planning frame at the taught
        # parking position, not Gazebo's world frame. Refuse a different dock.
        state = self.motion.call(self.sim_state, GetEntityState.Request(
            name='dell_server_3', reference_frame='datacenter_amr'))
        p, q = state.state.pose.position, state.state.pose.orientation
        expected_yaw = -math.pi / 2
        dot = abs(q.z * math.sin(expected_yaw / 2) + q.w * math.cos(expected_yaw / 2))
        if (not state.success or not math.hypot(p.x - 0.85, p.y) <= 0.01
                or not abs(p.z) <= 0.02 or not dot >= math.cos(math.radians(1) / 2)):
            raise RuntimeError('Gazebo rack 3 is not at the validated parking pose; arm stays idle')

    def prepare_rack(self):
        self.check_parking()
        folder = Path(get_package_share_directory('datacenter_moveit_config'))
        objects = load_rack(folder / 'scenes/dell_rack.scene')
        update = ApplyPlanningScene.Request()
        update.scene.is_diff = True
        update.scene.robot_state.is_diff = True
        update.scene.world.collision_objects = objects
        if not self.motion.call(self.motion.scene, update).success:
            raise RuntimeError('MoveIt rejected the rack collision scene')
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        scene = self.motion.call(self.scene_query, request).scene
        verify_rack(objects, scene.world.collision_objects)
        self.check_parking()
        self.get_logger().info('Verified four rack collision meshes and parked rack position')

    def move_to_perception_pose(self):
        self.until(self.parameters_client.service_is_ready, 90, 'MoveIt parameters unavailable')
        request = GetParameters.Request(names=['robot_description_semantic', 'use_sim_time'])
        response = self.result(self.parameters_client.call_async(request))
        if not (response.values[1].bool_value and self.get_parameter('use_sim_time').value):
            raise RuntimeError('Coordinator and move_group must both use Gazebo time')
        target = perception_joints(response.values[0].string_value)
        self.until(self.controller.server_is_ready, 90, 'Arm trajectory controller unavailable')
        self.prepare_rack()
        start_ns = self.get_clock().now().nanoseconds
        self.until(lambda: self.has_feedback(target, start_ns), 30, 'No fresh arm joint states')
        if self.execute and self.has_feedback(target, start_ns, at_goal=True):
            return self.get_clock().now()

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.start_state.is_diff = True
        goal.request.allowed_planning_time = 5.0
        goal.request.num_planning_attempts = 4
        goal.request.max_velocity_scaling_factor = self.motion.speed
        goal.request.max_acceleration_scaling_factor = self.motion.speed
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=angle, tolerance_above=0.002,
                            tolerance_below=0.002, weight=1.0)
            for name, angle in target.items()
        ])]
        goal.planning_options.plan_only = not self.execute
        self.get_logger().info(f'Planning arm/perception_pose (execute={self.execute})')
        self.motion.action(self.motion.plan, goal)
        if not self.execute:
            self.get_logger().info('Survey plan succeeded; no motion or marker scan requested')
            return None
        finished_ns = self.get_clock().now().nanoseconds
        self.until(lambda: self.has_feedback(target, finished_ns, at_goal=True),
                   10, 'MoveIt finished but measured joints did not confirm perception_pose')
        return self.get_clock().now()

    def scan(self, arrived, *, require_readings=False):
        matched = None

        def on_report(msg):
            nonlocal matched
            report = json.loads(msg.data)
            stamp = report['stamp']
            captured = stamp['sec'] * 1_000_000_000 + stamp['nanosec']
            age = self.get_clock().now().nanoseconds - captured
            if captured > arrived.nanoseconds and 0 <= age <= 2_000_000_000:
                matched = next((server for server in report['servers']
                                if server['server_id'] == self.server and server['aruco_id'] == self.marker
                                and (not require_readings or server['detections'])), None)
                if matched is not None:
                    matched = {**matched, 'capture': f"{stamp['sec']}.{stamp['nanosec']:09}",
                               'frame': report['frame_id'], 'width': report['width'],
                               'height': report['height']}

        sub = self.create_subscription(String, '/status_lights/detections', on_report, 1)
        try:
            self.until(lambda: matched, 60, f'No fresh detection of {self.server}, marker {self.marker}')
            self.get_logger().info(f'Confirmed {self.server}, ArUco {self.marker} after arrival')
            return matched
        finally:
            self.destroy_subscription(sub)


def main(args=None):
    init_simulation(args)
    node = MaintenanceCoordinator()
    try:
        arrived = node.move_to_perception_pose()
        if arrived is not None:
            node.get_logger().info('perception_pose confirmed; scanning fresh chassis detections')
            node.scan(arrived)
    finally:
        active = node.motion.active
        if rclpy.ok() and active is not None and active.accepted:
            rclpy.spin_until_future_complete(node, active.cancel_goal_async(), timeout_sec=5)
        node.destroy_node()
        rclpy.try_shutdown()


# TODO 4 — Extend marker acquisition for HDD jobs here.
# For HDDs, use fresh stamped target observations for the configured bay. An
# old frame delivered late or a different visible marker must not satisfy a job.
# End with a confirmed target or a timed-out scan, never an automatic press.






# TODO 5 — Job interface and main. Write dispatch, feedback, and shutdown here.
# Expose submit/status/approve/cancel operations to the dashboard backend.
# Delegate the workflows to maintenance_jobs. Cancel active motion and confirm
# its outcome before releasing ownership; web client disconnect is not a cancel.






# End of coordinator work area.
