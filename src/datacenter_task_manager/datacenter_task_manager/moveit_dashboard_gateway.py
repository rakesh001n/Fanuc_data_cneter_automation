"""MoveIt command gateway for the dashboard's explicit Send to Gazebo action.

Dashboard commands and status are JSON carried by rosbridge String topics.
Preview controls do not call this node; only a deliberate dashboard command
creates a MoveGroup goal.
"""

from collections import deque
import json
from functools import cached_property
import math
from pathlib import Path
import threading
import time
from xml.etree import ElementTree

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import GetEntityState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .rack_scene import load_rack, verify_rack


ARM_JOINTS = tuple(f'crx_J{i}' for i in range(1, 7))
NAMED_TARGETS = {'Home', 'perception_pose', 'joint_target'}
TERMINAL_STATES = {'succeeded', 'failed'}
TERMINAL_GOAL_STATUSES = {
    GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
}


def decode_command(raw):
    """Validate wire-level fields and return canonical joint order."""
    try:
        command = json.loads(raw)
    except (TypeError, json.JSONDecodeError) as exc:
        raise ValueError(f'Command is not valid JSON: {exc}') from exc
    if not isinstance(command, dict):
        raise ValueError('Command JSON must be an object')

    request_id = command.get('request_id')
    target_name = command.get('target_name')
    joint_names = command.get('joint_names')
    positions = command.get('positions')
    speed = command.get('speed_multiplier', 1.0)
    if type(speed) not in (int, float) or speed not in (0.5, 1, 2, 4):
        raise ValueError('speed_multiplier must be 0.5, 1, 2 or 4')
    if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
        raise ValueError('request_id must be a non-empty string of at most 128 characters')
    if target_name not in NAMED_TARGETS:
        raise ValueError(f'target_name must be one of {sorted(NAMED_TARGETS)}')
    if not isinstance(joint_names, list) or not isinstance(positions, list):
        raise ValueError('joint_names and positions must be arrays')
    if len(joint_names) != len(ARM_JOINTS) or len(positions) != len(ARM_JOINTS):
        raise ValueError('Exactly six joint names and positions are required')
    if any(not isinstance(name, str) for name in joint_names):
        raise ValueError('Every joint name must be a string')
    if len(set(joint_names)) != len(ARM_JOINTS) or set(joint_names) != set(ARM_JOINTS):
        raise ValueError(f'joint_names must contain exactly {", ".join(ARM_JOINTS)}')

    by_name = {}
    for name, position in zip(joint_names, positions):
        if isinstance(position, bool) or not isinstance(position, (int, float)):
            raise ValueError(f'{name} position must be numeric')
        value = float(position)
        if not math.isfinite(value):
            raise ValueError(f'{name} position must be finite')
        by_name[name] = value
    return request_id, target_name, {name: by_name[name] for name in ARM_JOINTS}, speed


def configure_motion_speed(request, speed, velocity_cap, acceleration_cap):
    if not all(0 < cap <= 1 for cap in (velocity_cap, acceleration_cap)):
        raise ValueError('MoveIt scaling caps must be in (0, 1]')
    request.max_velocity_scaling_factor = min(0.15 * speed, velocity_cap)
    request.max_acceleration_scaling_factor = min(0.15 * speed, acceleration_cap)
    request.num_planning_attempts = min(4, int(4 / speed))


def parse_robot_limits(robot_description):
    """Read six arm joint limits from MoveIt's effective robot_description."""
    root = ElementTree.fromstring(robot_description)
    limits = {}
    for name in ARM_JOINTS:
        joint = root.find(f"./joint[@name='{name}']")
        if joint is None:
            raise ValueError(f'URDF is missing arm joint {name}')
        if joint.get('type') == 'continuous':
            limits[name] = (None, None)
            continue
        limit = joint.find('limit')
        if limit is None or 'lower' not in limit.attrib or 'upper' not in limit.attrib:
            raise ValueError(f'URDF has no position limits for {name}')
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
            raise ValueError(f'URDF has invalid position limits for {name}')
        limits[name] = (lower, upper)
    return limits


def parse_named_targets(robot_description_semantic):
    """Read the two dashboard presets from the arm group in the SRDF."""
    root = ElementTree.fromstring(robot_description_semantic)
    targets = {}
    for target_name in ('Home', 'perception_pose'):
        state = root.find(
            f"./group_state[@group='arm'][@name='{target_name}']"
        )
        if state is None:
            raise ValueError(f'SRDF is missing arm group state {target_name}')
        values = {
            item.get('name'): float(item.get('value'))
            for item in state.findall('joint')
        }
        if set(values) != set(ARM_JOINTS) or not all(
            math.isfinite(value) for value in values.values()
        ):
            raise ValueError(f'SRDF group state {target_name} must define all six arm joints')
        targets[target_name] = {name: values[name] for name in ARM_JOINTS}
    return targets


class MoveItDashboardGateway(Node):
    """Validate explicit dashboard targets and execute them with MoveIt."""

    def __init__(self, *, arm_owner=None, parameter_overrides=None):
        super().__init__('moveit_dashboard_gateway', parameter_overrides=parameter_overrides)
        self.arm_owner = arm_owner
        self._goal_outstanding = False
        self.declare_parameter('max_velocity_scaling', 0.6)
        self.declare_parameter('max_acceleration_scaling', 0.6)
        self.declare_parameter('planning_time_s', 8.0)
        # This threshold reports slow acceptance; the original goal stays tracked.
        self.declare_parameter('goal_acceptance_timeout_s', 60.0)
        self.declare_parameter('action_timeout_s', 180.0)
        self.declare_parameter('joint_state_timeout_s', 2.0)
        self.declare_parameter('goal_tolerance_rad', 0.02)
        self.declare_parameter('verify_gazebo_rack_pose', False)

        self._status_pub = self.create_publisher(
            String, '/dashboard/move_arm/status', 10
        )
        self._command_sub = self.create_subscription(
            String,
            '/dashboard/move_arm/command',
            self._on_command,
            10,
        )
        self._joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_state,
            qos_profile_sensor_data,
        )

        self._move_group = ActionClient(self, MoveGroup, '/move_action')
        self._move_group_parameters_client = self.create_client(GetParameters, '/move_group/get_parameters')
        self._get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self._apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self._entity_state = self.create_client(
            GetEntityState, '/maintenance_sim/get_entity_state'
        )

        self._lock = threading.Lock()
        self._joint_condition = threading.Condition()
        self._joint_positions = {}
        self._joint_received_at = 0.0
        self._joint_sequence = 0
        self._active_request_id = None
        self._active_goal_handle = None
        self._worker = None
        self._stopping = False
        self._seen_ids = set()
        self._seen_order = deque()

    def _on_joint_state(self, message):
        values = dict(zip(message.name, message.position))
        if not all(name in values and math.isfinite(values[name]) for name in ARM_JOINTS):
            return
        with self._joint_condition:
            self._joint_positions = {name: float(values[name]) for name in ARM_JOINTS}
            self._joint_received_at = time.monotonic()
            self._joint_sequence += 1
            self._joint_condition.notify_all()

    def _publish_status(self, request_id, state, message):
        payload = {
            'request_id': request_id,
            'state': state,
            'message': str(message),
        }
        self._status_pub.publish(String(data=json.dumps(payload)))

    def _on_command(self, message):
        request_id = None
        try:
            request_id, target_name, positions, speed = decode_command(message.data)
        except ValueError as exc:
            # A malformed packet may not contain a usable request ID.
            try:
                raw = json.loads(message.data)
                if isinstance(raw, dict) and isinstance(raw.get('request_id'), str):
                    request_id = raw['request_id']
            except (TypeError, json.JSONDecodeError):
                pass
            self.get_logger().error(f'Rejected dashboard command: {exc}')
            self._publish_status(request_id, 'failed', exc)
            return

        with self._lock:
            if self._stopping:
                self._publish_status(request_id, 'failed', 'Gateway is shutting down')
                return
            if request_id in self._seen_ids:
                self._publish_status(request_id, 'failed', 'Duplicate request_id; request was not replayed')
                return
            if self._active_request_id is not None:
                self._publish_status(
                    request_id, 'failed',
                    f'Another move is active ({self._active_request_id})',
                )
                return
            if self._goal_outstanding:
                self._publish_status(request_id, 'failed', 'Previous arm goal has no confirmed outcome')
                return
            self._remember_request(request_id)
            if self.arm_owner is not None and not self.arm_owner.reserve_manual_move():
                self._publish_status(request_id, 'failed', 'Arm busy or awaiting recovery')
                return
            self._active_request_id = request_id

        self._publish_status(request_id, 'accepted', 'Dashboard target accepted')
        worker = threading.Thread(
            target=self._execute_request,
            args=(request_id, target_name, positions, speed),
            name=f'moveit-dashboard-{request_id[:12]}',
            daemon=True,
        )
        with self._lock:
            self._worker = worker
        worker.start()

    def _remember_request(self, request_id):
        self._seen_ids.add(request_id)
        self._seen_order.append(request_id)
        while len(self._seen_order) > 256:
            self._seen_ids.discard(self._seen_order.popleft())

    def _wait_future(self, future, timeout_s, description):
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout_s):
            raise TimeoutError(f'Timed out waiting for {description}')
        result = future.result()
        if result is None:
            raise RuntimeError(f'{description} returned no response')
        return result

    def _call(self, client, request, description, timeout_s=10.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError(f'{description} is unavailable')
        return self._wait_future(
            client.call_async(request), timeout_s, description
        )

    def _load_moveit_configuration(self):
        response = self._call(
            self._move_group_parameters_client,
            GetParameters.Request(names=[
                'robot_description',
                'robot_description_semantic',
                'use_sim_time',
            ]),
            'MoveIt parameters',
            timeout_s=15.0,
        )
        if len(response.values) != 3:
            raise RuntimeError('MoveIt returned an incomplete parameter response')
        robot_description = response.values[0].string_value
        semantic = response.values[1].string_value
        moveit_sim_time = response.values[2].bool_value
        node_sim_time = bool(self.get_parameter('use_sim_time').value)
        if not robot_description or not semantic:
            raise RuntimeError('MoveIt robot or semantic description is empty')
        if moveit_sim_time != node_sim_time:
            raise RuntimeError('Gateway and MoveIt must use the same use_sim_time setting')
        return parse_robot_limits(robot_description), parse_named_targets(semantic)

    def _validate_target(self, target_name, requested, limits, named_targets):
        positions = named_targets[target_name] if target_name in named_targets else requested
        for name, value in positions.items():
            lower, upper = limits[name]
            if lower is not None and not lower <= value <= upper:
                raise ValueError(
                    f'{name} target {value:.5f} rad is outside '
                    f'URDF limits [{lower:.5f}, {upper:.5f}]'
                )
        if target_name in named_targets:
            for name in ARM_JOINTS:
                if abs(requested[name] - positions[name]) > 1e-4:
                    raise ValueError(
                        f'Preview values do not match the saved SRDF pose {target_name}'
                    )
        return positions

    def _wait_for_fresh_joints(self):
        deadline = time.monotonic() + 15.0
        while not self._stopping:
            with self._joint_condition:
                fresh = time.monotonic() - self._joint_received_at
                if self._joint_sequence and fresh <= float(
                    self.get_parameter('joint_state_timeout_s').value
                ):
                    return
            if time.monotonic() >= deadline:
                raise TimeoutError('No fresh six-joint /joint_states feedback')
            time.sleep(0.05)
        raise RuntimeError('Gateway is shutting down')

    def _verify_rack_pose(self):
        if not self.get_parameter('verify_gazebo_rack_pose').value:
            return
        response = self._call(
            self._entity_state,
            GetEntityState.Request(
                name='dell_server_3',
                reference_frame='datacenter_amr',
            ),
            'Gazebo rack pose service',
            timeout_s=10.0,
        )
        if not response.success:
            raise RuntimeError('Gazebo did not return the rack 3 pose')
        pose = response.state.pose
        expected_yaw = -math.pi / 2
        dot = abs(
            pose.orientation.z * math.sin(expected_yaw / 2)
            + pose.orientation.w * math.cos(expected_yaw / 2)
        )
        if (
            abs(pose.position.x - 0.85) > 0.01
            or abs(pose.position.y) > 0.01
            or abs(pose.position.z) > 0.02
            or dot < math.cos(math.radians(1) / 2)
        ):
            raise RuntimeError(
                'Rack 3 is not at its validated dashboard-control pose; motion refused'
            )

    @cached_property
    def _expected_rack(self):
        # Only cache the installed reference mesh. Query the live scene for every move.
        share = Path(get_package_share_directory('datacenter_moveit_config'))
        return load_rack(share / 'scenes' / 'dell_rack.scene')

    def _ensure_collision_scene(self):
        expected = self._expected_rack
        query = GetPlanningScene.Request()
        query.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        scene = self._call(
            self._get_scene, query, 'MoveIt planning-scene query', timeout_s=15.0
        ).scene
        try:
            verify_rack(expected, scene.world.collision_objects)
            return
        except RuntimeError:
            pass

        update = ApplyPlanningScene.Request()
        update.scene.is_diff = True
        update.scene.robot_state.is_diff = True
        update.scene.world.collision_objects = expected
        result = self._call(
            self._apply_scene, update, 'MoveIt planning-scene update', timeout_s=15.0
        )
        if not result.success:
            raise RuntimeError('MoveIt rejected the rack collision geometry')
        scene = self._call(
            self._get_scene, query, 'MoveIt planning-scene verification', timeout_s=15.0
        ).scene
        verify_rack(expected, scene.world.collision_objects)

    def _feedback(self, request_id, feedback):
        state = str(getattr(feedback.feedback, 'state', '')).upper()
        if 'EXECUT' in state:
            self._publish_status(request_id, 'executing', state or 'MoveIt executing')
        elif state:
            self._publish_status(request_id, 'planning', state)

    def _track_goal_response(self, future, timeout, on_delay):
        """Wait for the original action response; a timeout alone proves nothing."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        deadline = time.monotonic() + timeout
        while not future.done():
            if self._stopping:
                raise RuntimeError('Gateway stopped before confirming the MoveIt goal outcome')
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                on_delay()
                deadline = time.monotonic() + 15.0
            else:
                done.wait(min(remaining, 0.2))
        result = future.result()
        if result is None:
            raise RuntimeError('MoveIt returned no action response')
        return result

    def _send_move_group_goal(self, request_id, positions, speed):
        timeout = float(self.get_parameter('action_timeout_s').value)
        if not self._move_group.wait_for_server(timeout_sec=15.0):
            raise TimeoutError('MoveIt /move_action server is unavailable')

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.pipeline_id = 'ompl'
        goal.request.allowed_planning_time = float(
            self.get_parameter('planning_time_s').value
        )
        configure_motion_speed(goal.request, speed,
                               self.get_parameter('max_velocity_scaling').value,
                               self.get_parameter('max_acceleration_scaling').value)
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(
                joint_name=name,
                position=positions[name],
                tolerance_above=0.005,
                tolerance_below=0.005,
                weight=1.0,
            )
            for name in ARM_JOINTS
        ])]
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False

        self._publish_status(request_id, 'planning', 'MoveIt is planning a collision-checked path')
        with self._lock:
            if self._stopping:
                raise RuntimeError('Gateway is shutting down')
            goal_future = self._move_group.send_goal_async(
                goal,
                feedback_callback=lambda feedback: self._feedback(request_id, feedback),
            )
            self._goal_outstanding = True
        handle = self._track_goal_response(
            goal_future,
            float(self.get_parameter('goal_acceptance_timeout_s').value),
            lambda: self._publish_status(
                request_id, 'planning', 'MoveIt is slow to acknowledge the goal. Still tracking the original request.'),
        )
        if not handle.accepted:
            self._goal_outstanding = False
            raise RuntimeError('MoveIt rejected the arm target')
        with self._lock:
            self._active_goal_handle = handle

        result_future = handle.get_result_async()
        cancel_requested = False

        def on_execution_delay():
            nonlocal cancel_requested
            if result_future.done():
                return
            if not cancel_requested:
                cancel_requested = True
                try:
                    handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().error(f'Could not send MoveIt cancellation: {exc}')
            self._publish_status(
                request_id, 'executing',
                'MoveIt execution timed out. Waiting for a terminal result before releasing the arm.')

        result = self._track_goal_response(result_future, timeout, on_execution_delay)
        if result.status not in TERMINAL_GOAL_STATUSES:
            raise RuntimeError(f'MoveIt returned an unconfirmed goal status ({result.status})')
        self._goal_outstanding = False
        if result.status == GoalStatus.STATUS_CANCELED:
            raise RuntimeError('MoveIt confirmed the arm goal was canceled')
        error_code = result.result.error_code.val
        if error_code == MoveItErrorCodes.INVALID_MOTION_PLAN:
            raise RuntimeError(
                'MoveIt rejected the planned path during validation. '
                'See the move_group log for the invalid states or collision contacts.'
            )
        if error_code == MoveItErrorCodes.CONTROL_FAILED:
            raise RuntimeError(
                'MoveIt planned the path, but arm_controller could not execute it. '
                'Verify arm_controller is active and its '
                '/arm_controller/follow_joint_trajectory action server is available.'
            )
        if error_code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt failed with error code {error_code}')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('MoveIt aborted the arm goal')
        return result

    def _confirm_measured_target(self, positions, started_sequence):
        tolerance = float(self.get_parameter('goal_tolerance_rad').value)
        deadline = time.monotonic() + 10.0
        with self._joint_condition:
            while not self._stopping:
                if (
                    self._joint_sequence > started_sequence
                    and time.monotonic() - self._joint_received_at
                    <= float(self.get_parameter('joint_state_timeout_s').value)
                    and all(
                        abs(self._joint_positions[name] - positions[name]) <= tolerance
                        for name in ARM_JOINTS
                    )
                ):
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._joint_condition.wait(min(remaining, 0.2))
        raise TimeoutError('MoveIt returned success, but measured joints did not confirm the target')

    def _execute_request(self, request_id, target_name, requested, speed):
        try:
            self._wait_for_fresh_joints()
            limits, named_targets = self._load_moveit_configuration()
            positions = self._validate_target(
                target_name, requested, limits, named_targets
            )
            self._verify_rack_pose()
            self._ensure_collision_scene()
            with self._joint_condition:
                start_sequence = self._joint_sequence
            self._send_move_group_goal(request_id, positions, speed)
            self._confirm_measured_target(positions, start_sequence)
            state, message = 'succeeded', 'Measured joints reached the requested target'
        except Exception as exc:
            self.get_logger().error(f'Dashboard move {request_id} failed: {exc}')
            state, message = 'failed', str(exc)
        finally:
            with self._lock:
                if self.arm_owner is not None:
                    self.arm_owner.finish_manual_move(self._goal_outstanding)
                self._active_goal_handle = None
                self._active_request_id = None
                self._worker = None
        self._publish_status(request_id, state, message)

    def stop(self):
        with self._lock:
            self._stopping = True
            goal = self._active_goal_handle
            worker = self._worker
        if goal is not None and goal.accepted:
            try:
                future = goal.cancel_goal_async()
                self._wait_future(future, 5.0, 'MoveIt cancellation')
            except Exception as exc:
                self.get_logger().error(f'Could not confirm MoveIt cancellation: {exc}')
        with self._joint_condition:
            self._joint_condition.notify_all()
        if worker is not None and worker.is_alive():
            worker.join(timeout=5.0)


def main(args=None):
    rclpy.init(args=args)
    gateway = MoveItDashboardGateway()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(gateway)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        gateway.stop()
        executor.shutdown(timeout_sec=5.0)
        gateway.destroy_node()
        rclpy.try_shutdown()
