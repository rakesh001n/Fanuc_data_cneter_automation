"""Preview one Gazebo HDD approach; optionally press, withdraw and verify ejection."""
from collections import deque
from copy import deepcopy
import math
import time

import message_filters
import numpy as np
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from geometry_msgs.msg import PointStamped, Pose, Vector3Stamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import DisplayTrajectory
from moveit_msgs.srv import GetPositionFK
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import String, Float64MultiArray
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes
from datacenter_server_control.srv import CheckPressClearance
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformListener, TransformException

from .motion import Motion, box, offset


FRAME = 'crx_base_link'
ARM_JOINTS = tuple(f'crx_J{i}' for i in range(1, 7))


def stable_face(samples):
    """Return button pose with +X inward, +Y horizontal across the face."""
    positions, normals = (np.asarray(values) for values in zip(*samples))
    for array, tolerance in ((positions, 0.005), (normals, 2*math.sin(math.radians(5)/2))):
        if np.max(np.linalg.norm(array[:, None] - array, axis=2)) > tolerance:
            return None
    x = normals.mean(axis=0)
    x /= np.linalg.norm(x)
    y = np.cross([0., 0., 1.], x)
    if np.linalg.norm(y) < 0.2:
        return None
    y /= np.linalg.norm(y)
    q = Rotation.from_matrix(np.column_stack((x, y, np.cross(x, y)))).as_quat()
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, positions.mean(axis=0))
    quat = pose.orientation
    quat.x, quat.y, quat.z, quat.w = map(float, q)
    return pose


def forward_axis(pose):
    q = pose.orientation
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).apply([1., 0., 0.])


def position(pose):
    p = pose.position
    return np.array([p.x, p.y, p.z])


def face_matches(reference, current, position_tolerance=0.005,
                 angle_tolerance=math.radians(5)):
    """Compare vision geometry without treating gripper roll as a face change."""
    if np.linalg.norm(position(reference) - position(current)) > position_tolerance:
        return False
    return np.dot(forward_axis(reference), forward_axis(current)) >= math.cos(angle_tolerance)


class Prepress(Node):
    def __init__(self, *, parameter_overrides=None, cancel_requested=None):
        super().__init__('hdd_prepress', parameter_overrides=parameter_overrides,
                         use_global_arguments=parameter_overrides is None)
        self.cancel_requested = cancel_requested
        self.standoff = self.param('standoff_m', 0.05)
        self.execute = self.param('execute', False)
        self.press = self.param('press', False)
        self.bay_id = self.param('bay_id', -1)
        self.gripper_open = self.param('gripper_opening_m', 0.035)
        self.execution_timeout = self.param('execution_timeout_s', 300.)
        if not math.isfinite(self.execution_timeout) or self.execution_timeout <= 0:
            raise ValueError('execution_timeout_s must be positive')
        if self.press and self.bay_id not in range(24):
            raise ValueError('Press mode requires the same bay_id (0..23) as the scene')
        if not 0.01 <= self.standoff <= 0.3:
            raise ValueError('standoff_m must be between 0.01 and 0.30 metres')
        self.motion = Motion(self, default_frame=FRAME)
        if self.motion.frame != FRAME:
            raise ValueError(f'planning_frame must be {FRAME}')
        self.samples = deque(maxlen=3)
        self.last_stamp = 0
        self.display = self.create_publisher(DisplayTrajectory, '/display_planned_path', 1)
        prefix = f'/bay/id_{self.bay_id}'
        self.bay_state = ''
        self.state_received = 0.
        self.monitor_bay = False
        self.contact_received = 0.
        self.contact_status = ''
        self.press_motion = False
        self.joint_samples = deque(maxlen=128)
        self.finger_position = None
        self.reported_speeds = ()
        self.inward_result = 'not dispatched'
        self.jaw = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 2)
        self.create_subscription(
            JointState, '/joint_states', self.on_joints,
            rclpy.qos.qos_profile_sensor_data)
        if self.press:
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.clearance = self.create_client(CheckPressClearance, prefix+'/check_clearance')
            self.fk = self.create_client(GetPositionFK, '/compute_fk')
            self.eject = self.create_client(Trigger, prefix+'/eject')
            self.create_subscription(String, prefix+'/state', self.on_state, 10)
            self.create_subscription(String, prefix+'/contact_status', self.on_contact, 10)
            self.roll_deg = self.param('press_roll_deg', 0.)
            if not math.isfinite(self.roll_deg):
                raise ValueError('press_roll_deg must be finite')
        target = message_filters.Subscriber(self, PointStamped,
                                            prefix+'/target' if self.press else '/hdd_btn_target')
        normal = message_filters.Subscriber(self, Vector3Stamped,
                                            prefix+'/inward' if self.press else '/hdd_face_inward')
        self.sync = message_filters.TimeSynchronizer([target, normal], 12)
        self.sync.registerCallback(self.observe)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def observe(self, target, normal):
        if target.header.frame_id != FRAME or normal.header.frame_id != FRAME:
            return
        p, n = target.point, normal.vector
        position = np.array([p.x, p.y, p.z])
        direction = np.array([n.x, n.y, n.z])
        stamp = Time.from_msg(target.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        if (not 0 <= age <= 1e9 or stamp <= self.last_stamp or
                not np.isfinite(position).all() or not np.isclose(np.linalg.norm(direction), 1.)):
            return
        if stamp - self.last_stamp > 1e9:
            self.samples.clear()
        self.last_stamp = stamp
        self.samples.append((position, direction))

    def until(self, ready, seconds, reason):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.cancel_requested is not None and self.cancel_requested():
                raise RuntimeError('Cancel requested')
            if self.monitor_bay:
                if time.monotonic() - min(self.state_received,self.contact_received) > 5:
                    raise RuntimeError(f'Bay {self.bay_id}: loss of state or contact feedback')
                if not self.press_motion and self.bay_state in ('FORCE_LIMIT', 'CONTACT_STOP'):
                    raise RuntimeError(f'Bay {self.bay_id}: {self.bay_state}: {self.contact_status}')
            if ready():
                return
        raise TimeoutError(reason)

    def result(self, future):
        self.until(future.done, 90., 'MoveIt request timed out')
        return future.result()

    def execution_result(self, future, stop_requested=None):
        try:
            self.until(lambda: future.done() or (stop_requested and stop_requested()),
                       self.execution_timeout, 'Trajectory execution result timed out')
        except TimeoutError:
            cancel = self.motion.active.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.)
            if not future.done():
                raise RuntimeError('Execution deadline exceeded; stop has not been confirmed')
        if stop_requested and stop_requested() and not future.done():
            cancel = self.motion.active.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.)
            if not future.done():
                raise RuntimeError('Inward trajectory stop not confirmed; holding, no retract')
            response = future.result()
            if (response.status == GoalStatus.STATUS_CANCELED or
                    response.result.error_code.val == MoveItErrorCodes.PREEMPTED):
                self.inward_result = f'stopped (action status {response.status})'
                return None
        response = future.result()
        if stop_requested:
            self.inward_result = f'action status {response.status}, MoveIt {response.result.error_code.val}'
        return response

    def on_state(self, msg):
        self.bay_state = msg.data
        self.state_received = time.monotonic()

    def on_contact(self, msg):
        self.contact_status = msg.data
        self.contact_received = time.monotonic()

    def on_joints(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        positions = dict(zip(msg.name, msg.position))
        self.finger_position = positions.get('left_finger_joint')
        values = [positions.get(name, math.nan) for name in ARM_JOINTS]
        velocities = dict(zip(msg.name, msg.velocity))
        self.reported_speeds = tuple(round(velocities.get(name, math.nan), 4) for name in ARM_JOINTS)
        if not all(map(math.isfinite, values)) or stamp <= 0:
            self.joint_samples.clear()
            return
        if self.joint_samples and not 0 < stamp-self.joint_samples[-1][0] <= 80_000_000:
            self.joint_samples.clear()
        self.joint_samples.append((stamp, values))

    def wait_for_stop(self):
        after = self.get_clock().now().nanoseconds
        self.joint_samples.clear()
        measured = None
        detail = 'no complete post-action joint/TF window'

        def settled():
            nonlocal detail, measured
            now = self.get_clock().now().nanoseconds
            try:
                latest = self.tf.lookup_transform(FRAME, 'grasp_tcp', Time())
                tf_stamp = Time.from_msg(latest.header.stamp).nanoseconds
            except TransformException as exc:
                detail = str(exc)
                return False
            window = [(stamp, pos) for stamp, pos in self.joint_samples
                      if max(after, now-400_000_000) < stamp <= min(tf_stamp, now)]
            if (len(window) < 4 or now-window[-1][0] > 150_000_000 or
                    window[-1][0]-window[0][0] < 200_000_000):
                return False
            excursion = np.ptp([pos for _, pos in window], axis=0).max()
            detail = f'joint excursion {excursion:.6f} rad'
            if excursion > 0.0005:
                return False
            try:
                samples = [self.tf.lookup_transform(FRAME, 'grasp_tcp', Time(nanoseconds=stamp)).transform
                           for stamp, _ in window]
            except TransformException as exc:
                detail += f'; TCP feedback unavailable: {exc}'
                return False
            xyz = [s.translation for s in samples]
            span = np.linalg.norm(np.ptp([(p.x,p.y,p.z) for p in xyz], axis=0))
            rotations = Rotation.from_quat([(q.x,q.y,q.z,q.w) for q in (s.rotation for s in samples)])
            angle = (rotations[0].inv()*rotations).magnitude().max()
            detail += f'; TCP excursion {span:.6f} m, {math.degrees(angle):.3f} deg'
            if span > 0.0005 or angle > math.radians(0.1):
                return False
            last = samples[-1]
            measured = Pose(orientation=last.rotation)
            measured.position.x = last.translation.x
            measured.position.y = last.translation.y
            measured.position.z = last.translation.z
            return True

        try:
            self.until(settled, 20., 'Stop verification timed out')
        except TimeoutError as exc:
            raise RuntimeError(f'No verified stop; no retract: {detail}; action={self.inward_result}; '
                               f'joint velocities={self.reported_speeds}; '
                               f'{self.bay_state}: {self.contact_status}') from exc
        self.get_logger().info(f'Stop verified: {detail}; action={self.inward_result}; '
                               f'{self.bay_state}: {self.contact_status}; velocities={self.reported_speeds}')
        return measured

    def transform(self, parent, child):
        # Verify at a simulation tick *after* the request. /clock and dynamic TF
        # arrive independently; keep spinning until TF covers that same tick.
        start = self.get_clock().now()
        requested = None
        stamped = None
        detail = 'waiting for /clock to advance'

        def available():
            nonlocal requested, stamped, detail
            now = self.get_clock().now()
            if now <= start:
                return False
            if requested is None or (now - requested).nanoseconds >= 1_000_000_000:
                requested = now
            if now < requested:
                return False
            try:
                stamped = self.tf.lookup_transform(parent, child, requested)
            except TransformException as exc:
                detail = str(exc)
                return False
            return True

        try:
            self.until(available, 10., 'TCP feedback timed out')
        except TimeoutError as exc:
            raise RuntimeError(f'No fresh TF {parent} <- {child} within 10 wall seconds: '
                               f'{detail}') from exc
        return stamped.transform

    def pad_y(self):
        # The finger ends and TCP share their forward coordinate; jaw opening varies.
        return self.transform('grasp_tcp', 'left_finger_link').translation.y

    def open_gripper(self):
        """Open the jaws before clearance checking and the approach plan.

        The dashboard starts with the simulated gripper closed.  Checking the
        sweep at that opening makes the 15.5 mm HDD collide with the 10 mm
        closed gap, so every roll is rejected before any arm motion is
        planned.
        """
        if not 0 < self.gripper_open <= 0.035:
            raise ValueError('gripper_opening_m must be in (0, 0.035]')
        self.jaw.publish(Float64MultiArray(data=[float(self.gripper_open)]))
        self.until(
            lambda: self.finger_position is not None
            and self.finger_position >= self.gripper_open - 0.001,
            10.,
            'Gripper did not reach the open position before clearance checking',
        )

    def sweep(self, face, standoff):
        tf = self.tf.lookup_transform('base_footprint', FRAME, Time())
        req = CheckPressClearance.Request()
        req.pad_contact = do_transform_pose(face, tf)
        req.standoff = standoff
        return self.motion.call(self.clearance, req)

    def eject_bay(self):
        self.until(self.eject.service_is_ready, 10., 'Bay eject service unavailable')
        response = self.result(self.eject.call_async(Trigger.Request()))
        if not response.success:
            raise RuntimeError(f'Bay {self.bay_id} rejected ejection: {response.message}')

    def plan_press_approach(self, face, pad_y, guard):
        q = face.orientation
        rotation = Rotation.from_quat([q.x,q.y,q.z,q.w])
        obstructions = []
        for delta in (0., 180., 90., -90., 45., -45., 135., -135.):
            roll = self.roll_deg + delta
            candidate = deepcopy(face)
            q = candidate.orientation
            q.x,q.y,q.z,q.w = map(float, (rotation*Rotation.from_euler('x',roll,degrees=True)).as_quat())
            check = self.sweep(candidate, self.standoff)
            if check.clear:
                contact = offset(candidate, y=-pad_y)
                goal = offset(contact, x=-self.standoff)
                plan = self.motion.transit(goal, plan_only=True, obstacles=[guard])
                endpoint = self.planned_tcp(plan)
                distance, check = self.reached_sweep(endpoint, contact, pad_y)
                if check.clear:
                    self.get_logger().info(f'Planned endpoint has clear finger sweeps at {roll:g} degrees roll')
                    return contact, goal, plan
                self.get_logger().info(f'Planned stroke at {roll:g} degrees: {distance:.4f} m')
            self.get_logger().info(f'Roll {roll:g}: {check.detail}')
            if check.detail not in obstructions:
                obstructions.append(check.detail)
        raise RuntimeError(
            f'Bay {self.bay_id}: no planned approach with a clear finger sweep; '
            f'no plan to approve. {"; ".join(obstructions)}')

    def planned_tcp(self, plan):
        trajectory = plan.planned_trajectory.joint_trajectory
        if not trajectory.points:
            raise RuntimeError('MoveIt returned an empty approach trajectory')
        request = GetPositionFK.Request()
        request.header.frame_id = FRAME
        request.fk_link_names = ['grasp_tcp']
        request.robot_state = deepcopy(plan.trajectory_start)
        joints = request.robot_state.joint_state
        positions = dict(zip(joints.name, joints.position))
        positions.update(zip(trajectory.joint_names, trajectory.points[-1].positions))
        joints.name = list(positions)
        joints.position = list(positions.values())
        joints.velocity = []
        joints.effort = []
        result = self.motion.call(self.fk, request)
        if (result.error_code.val != MoveItErrorCodes.SUCCESS or len(result.pose_stamped) != 1
                or result.pose_stamped[0].header.frame_id != FRAME):
            raise RuntimeError('MoveIt could not verify the planned standoff endpoint')
        return result.pose_stamped[0].pose

    def verify_pose(self, goal):
        actual = self.transform(FRAME, 'grasp_tcp')
        p, t = goal.position, actual.translation
        error = math.dist((p.x, p.y, p.z), (t.x, t.y, t.z))
        q, r = goal.orientation, actual.rotation
        angle = (Rotation.from_quat([q.x, q.y, q.z, q.w]).inv() *
                 Rotation.from_quat([r.x, r.y, r.z, r.w])).magnitude()
        if error > 0.003 or angle > math.radians(3):
            raise RuntimeError(f'TCP missed verified pose: {error:.4f} m, {math.degrees(angle):.2f} deg')
        tcp = Pose(orientation=actual.rotation)
        tcp.position.x, tcp.position.y, tcp.position.z = t.x, t.y, t.z
        return tcp

    def reached_sweep(self, tcp, contact, pad_y):
        distance = float((position(contact) - position(tcp)) @ forward_axis(tcp))
        return distance, self.sweep(offset(tcp, x=distance, y=pad_y), distance)

    def press_and_retract(self, contact, goal, pad_y):
        tcp = self.verify_pose(goal)
        if abs(self.pad_y()-pad_y) > 0.001 or self.bay_state != 'LATCHED':
            raise RuntimeError('Jaw position or selected latch changed before press')
        # Check the stroke again from the reached (not nominal) fingertip pose.
        distance, check = self.reached_sweep(tcp, contact, pad_y)
        if not check.clear and self.sweep(offset(contact, y=pad_y), self.standoff).clear:
            # Correct small tracking errors by returning to the approved
            # standoff, with MoveIt collision checking and no press motion.
            self.get_logger().info(f'Correcting standoff before press: {check.detail}')
            self.motion.straight(goal, speed=0.05)
            tcp = self.verify_pose(goal)
            if abs(self.pad_y()-pad_y) > 0.001 or self.bay_state != 'LATCHED':
                raise RuntimeError('Jaw position or selected latch changed during standoff correction')
            distance, check = self.reached_sweep(tcp, contact, pad_y)
        if not check.clear:
            raise RuntimeError(f'Reached standoff has no clear finger sweep: {check.detail}')
        self.press_motion = True
        press_target = offset(tcp, x=distance+0.002)
        self.get_logger().info(
            f'Pressing along checked Cartesian path ({distance+0.002:.4f} m)')
        self.motion.straight(
            press_target, speed=0.02,
            stop_requested=lambda: self.bay_state != 'LATCHED',
            incremental=True, start=tcp, max_segment=0.001)
        measured = self.wait_for_stop()
        # Leave 150 mm of viewing distance past the 100 mm carrier travel.
        # At a 180-degree press roll the marker is outside the wrist image at
        # the old 60 mm viewing distance, even though the fingers are clear.
        inward = forward_axis(contact)
        withdrawal = max(0.25, self.standoff) + (position(measured)-position(contact)) @ inward
        clear = deepcopy(measured)
        clear.position.x,clear.position.y,clear.position.z = map(float,position(measured)-withdrawal*inward)
        self.get_logger().info(
            f'Withdrawing along checked Cartesian path ({withdrawal:.4f} m)')
        self.motion.straight(
            clear, speed=0.05, incremental=True, start=measured,
            max_segment=0.01)
        self.verify_pose(clear)
        self.press_motion = False
        if self.bay_state == 'CONTACT_STOP':
            # The arm is now clear. A contact stop can still be followed by
            # the carrier's deterministic 100 mm ejection.
            self.monitor_bay = False
            self.eject_bay()
            self.until(lambda: self.bay_state == 'EJECTED', 30.,
                       'No confirmed carrier ejection after contact stop')
        elif self.bay_state not in ('PRESSED','EJECTING','EJECTED'):
            raise RuntimeError(f'Retracted without a confirmed press: {self.bay_state}, '
                               f'{self.contact_status}')
        if self.bay_state != 'EJECTED':
            self.until(lambda: self.bay_state == 'EJECTED', 30., 'No confirmed carrier ejection')
        self.get_logger().info(f'Bay {self.bay_id}: retracted, ejection confirmed')

    def acquire(self):
        self.samples.clear()
        # Require new captures, including after the operator reviewed the trajectory.
        self.last_stamp = self.get_clock().now().nanoseconds
        self.until(lambda: len(self.samples) == 3 and stable_face(self.samples) is not None,
                   60., 'No three fresh stable observations; check target, face normal and /clock')
        return stable_face(self.samples)

    def run(self, *, confirm_plan=None):
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Use the Gazebo scene and set use_sim_time:=true')
        self.until(lambda: ('gazebo', '/') in self.get_node_names_and_namespaces(),
                   5., 'Gazebo is not visible')
        if self.press:
            self.until(lambda: self.bay_state == 'LATCHED' and self.contact_status == 'CLEAR',
                       10., 'No clear, latched bay; check contact_status and restart updated scene')
            self.monitor_bay = True
        vision_face = self.acquire()
        if self.press:
            self.open_gripper()
        pad_y = self.pad_y() if self.press else 0.
        # Protect only the local server face around the selected button when
        # the Gazebo rack mesh is absent from MoveIt.  The previous broad
        # 0.20 x 0.60 x 0.60 m box overlapped crx_J2_link in the approach
        # start state and caused MoveIt to return the generic 99999 failure.
        # +X points into the server, so this shallow box stays behind the
        # button face and does not occupy the valid TCP standoff.
        guard = box('prepress_face', FRAME, offset(vision_face, x=0.03),
                    [0.04, 0.18, 0.16])
        if self.press:
            contact, goal, plan = self.plan_press_approach(vision_face, pad_y, guard)
        else:
            goal = offset(vision_face, x=-self.standoff)
            plan = self.motion.transit(goal, plan_only=True, obstacles=[guard])
        trajectory = plan.planned_trajectory
        if not trajectory.joint_trajectory.points:
            raise RuntimeError('MoveIt returned an empty trajectory')
        self.display.publish(DisplayTrajectory(trajectory_start=plan.trajectory_start,
                                              trajectory=[trajectory]))
        self.get_logger().info(f'Planned grasp_tcp {self.standoff:.3f} m before button: {goal}')
        confirm = f'PRESS {self.bay_id}' if self.press else 'MOVE'
        if not self.execute:
            return
        # Terminal use keeps the typed confirmation; the dashboard supplies a
        # job-specific approval after the same RViz preview has been published.
        approved = (confirm_plan() if confirm_plan is not None else
                    input(f'Review the approach in RViz. Type {confirm} to execute: ') == confirm)
        if not approved:
            return
        if self.press:
            self.monitor_bay = False
            self.state_received = self.contact_received = 0.
            self.until(lambda: min(self.state_received,self.contact_received) > 0
                       and self.bay_state == 'LATCHED' and self.contact_status == 'CLEAR',
                       5., 'No latched bay heartbeat after confirmation')
            self.monitor_bay = True
        # The latched plan must still correspond to the observed button and face.
        self.acquire()
        current_face = stable_face(self.samples)
        if not face_matches(vision_face, current_face):
            raise RuntimeError('Button or orientation changed during preview; rerun to replan')
        if self.press and self.bay_state != 'LATCHED':
            raise RuntimeError('Selected bay is not latched')
        self.motion.action(self.motion.execute, ExecuteTrajectory.Goal(trajectory=trajectory))
        self.get_logger().info('Pre-press approach completed')
        if self.press:
            self.press_and_retract(contact, goal, pad_y)


def main(args=None):
    init_simulation(args)
    node = Prepress()
    try:
        node.run()
    except (RuntimeError, TimeoutError, EOFError) as exc:
        raise SystemExit(str(exc))
    finally:
        if node.motion.active and rclpy.ok():
            rclpy.spin_until_future_complete(node, node.motion.active.cancel_goal_async(),
                                             timeout_sec=3.)
        node.destroy_node()
        rclpy.try_shutdown()
