"""ROS services for one dashboard-controlled Gazebo HDD job at a time."""

import json
import math
import time
from threading import Event, Lock, Thread
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import PointStamped
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from datacenter_server_control.srv import HddDashboardCommand, InspectionTarget

from .grasp import Grasp
from .maintenance_coordinator import MaintenanceCoordinator
from .moveit_dashboard_gateway import MoveItDashboardGateway
from .prepress import Prepress


class HddDashboardCoordinator(Node):
    """Keep approvals, motion ownership and results in ROS across page reloads."""

    def __init__(self):
        super().__init__('hdd_dashboard_coordinator')
        self.bay_id = self.declare_parameter('bay_id', 1).value
        self.approval_timeout = self.declare_parameter('approval_timeout_s', 120.0).value
        if not self.get_parameter('use_sim_time').value or self.bay_id not in range(24):
            raise ValueError('The dashboard HDD job requires Gazebo and a bay ID from 0 to 23')
        if not math.isfinite(self.approval_timeout) or self.approval_timeout <= 0:
            raise ValueError('approval_timeout_s must be finite and positive')

        self.lock = Lock()
        self.worker = None
        self.manual_move = False
        self.inspection_enabled = self.declare_parameter('dashboard_inspection', False).value
        self.inspection_target = self.declare_parameter('target_server_id', 'rack_3_server_2').value
        self.inspection_message = 'Ready for inspection'
        self.inspection = {'id': '', 'state': 'IDLE', 'report': None}
        self.cancelled = Event()
        self.approved = Event()
        self.approval_deadline = 0.0
        self.job_id = ''
        # Changes whenever the launch/coordinator process is restarted. The
        # browser uses this to discard occupancy from an older Gazebo run.
        self.instance_id = uuid4().hex
        self.placed_bays = set()
        self.state = 'IDLE'
        self.stage = 'IDLE'
        self.message = 'Waiting for a removal request'
        self.bay_feedback = ('', 0.0)
        self.contact_feedback = ('', 0.0)
        self.bay_subscriptions = []
        self._watch_bay()

        prefix = '/dashboard/hdd'
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, prefix + '/status', qos)
        self.stage_pub = self.create_publisher(String, '/hdd_task/state', qos)
        # Browser commands go through rosbridge. Only prepare creates a job;
        # approve and cancel must echo its ID and bay. get_status is read-only.
        self.create_service(HddDashboardCommand, prefix + '/prepare', self.prepare)
        self.create_service(HddDashboardCommand, prefix + '/approve', self.approve)
        self.create_service(HddDashboardCommand, prefix + '/cancel', self.cancel)
        self.create_service(Trigger, prefix + '/get_status', self.get_status)
        if self.inspection_enabled:
            self.create_service(Trigger, '/dashboard/inspection/start', self.inspect)
            self.create_service(Trigger, '/dashboard/inspection/cancel', self.cancel_inspection)
            self.create_service(InspectionTarget, '/dashboard/inspection/select', self.select_inspection_target)
            self.create_service(HddDashboardCommand, prefix + '/select', self.select_bay)
            self.selection_pub = self.create_publisher(Int32, prefix + '/selected_bay', qos)
            self.selection_pub.publish(Int32(data=self.bay_id))
        self.create_timer(1.0, self.heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._publish()

    def _watch_bay(self):
        for sub in self.bay_subscriptions:
            self.destroy_subscription(sub)
        self.bay_feedback = self.contact_feedback = ('', 0.0)
        self.target_stamp = None
        self.selected_at = self.get_clock().now().nanoseconds
        prefix = f'/bay/id_{self.bay_id}'
        self.bay_subscriptions = [
            self.create_subscription(String, prefix + '/state', self._bay_state, 10),
            self.create_subscription(String, prefix + '/contact_status', self._contact_state, 10),
            self.create_subscription(PointStamped, prefix + '/target', self._target, 1)]

    def _target(self, msg):
        self.target_stamp = Time.from_msg(msg.header.stamp).nanoseconds

    def _visible(self):
        return (self.target_stamp is not None and self.target_stamp > self.selected_at
                and 0 <= self.get_clock().now().nanoseconds - self.target_stamp <= 2_000_000_000)

    def _can_select(self):
        return (self.inspection_enabled and not self.manual_move and self.state != 'RECOVERY_REQUIRED'
                and (self.worker is None or not self.worker.is_alive()))

    def select_bay(self, request, response):
        with self.lock:
            if request.bay_id not in range(24):
                response.message = 'Select a bay ID from 0 to 23'
                return response
            if not self._can_select():
                response.message = (
                    self.message if self.state == 'RECOVERY_REQUIRED'
                    else 'Another arm job is active' if self.inspection_enabled
                    else 'Bay selection is disabled in this launch')
                return response
            # After placement, the operator confirms the deck is clear against
            # that completed job before the next drive can use the drop point.
            if request.job_id != (self.job_id if self.state == 'COMPLETE' else ''):
                response.message = 'Confirm the completed job and clear the AMR deck first'
                return response
            self.bay_id = request.bay_id
            self.job_id = ''
            self._watch_bay()
            self.selection_pub.publish(Int32(data=self.bay_id))
            self._update('IDLE', 'IDLE', 'Waiting for the selected drive and its wrist-camera target')
            response.success = True
            response.message = self.message
            return response

    def _bay_state(self, message):
        with self.lock:
            self.bay_feedback = (message.data, time.monotonic())
            if message.data == 'PLACED':
                self.placed_bays.add(self.bay_id)
            elif message.data == 'LATCHED':
                self.placed_bays.discard(self.bay_id)

    def _contact_state(self, message):
        self.contact_feedback = (message.data, time.monotonic())

    def _bay_ready(self):
        bay, bay_time = self.bay_feedback
        contact, contact_time = self.contact_feedback
        return bay == 'LATCHED' and contact == 'CLEAR' and (
            time.monotonic() - min(bay_time, contact_time) <= 5.0)

    def _status(self):
        return json.dumps({
            'selectable_bays': self.inspection_enabled,
            'can_select': self._can_select(),
            'target_visible': self._visible(),
            'inspection_target': self.inspection_target if self.inspection_enabled else None,
            'inspection_message': self.inspection_message,
            'inspection': self.inspection,
            'can_inspect': self.inspection_enabled and self._arm_available(),
            'instance_id': self.instance_id,
            'placed_bays': sorted(self.placed_bays),
            'bay_id': self.bay_id,
            'job_id': self.job_id,
            'state': self.state,
            'stage': self.stage,
            'message': self.message,
            'bay_ready': self._bay_ready(),
            'can_prepare': self.state in ('IDLE', 'FAILED', 'CANCELLED')
            and self._arm_available() and self._bay_ready(),
        })

    def _arm_available(self):
        return not self.manual_move and self.state not in ('COMPLETE', 'RECOVERY_REQUIRED') and (
            self.worker is None or not self.worker.is_alive())

    def reserve_manual_move(self):
        with self.lock:
            if not self._arm_available():
                return False
            self.manual_move = True
            return True

    def finish_manual_move(self, goal_outstanding):
        with self.lock:
            self.manual_move = False
            if goal_outstanding:
                self._update('RECOVERY_REQUIRED', 'RECOVERY_REQUIRED',
                             'Manual arm motion has no confirmed terminal result')

    def inspect(self, request, response):
        with self.lock:
            if not self._arm_available():
                response.message = 'Arm busy or awaiting recovery'
                return response
            self.cancelled.clear()
            self.inspection_message = 'Moving to survey pose and waiting for fresh detector readings'
            self.inspection = {'id': uuid4().hex, 'state': 'RUNNING', 'report': None}
            self.worker = Thread(target=self._inspect, name='dashboard-inspection')
            self.worker.start()
            response.success = True
            response.message = self.inspection_message
            return response

    def cancel_inspection(self, request, response):
        with self.lock:
            if self.inspection['state'] != 'RUNNING':
                response.message = 'No running inspection to cancel'
                return response
            self.cancelled.set()
            self.inspection['state'] = 'CANCELLING'
            self.inspection_message = 'Stopping the inspection and confirming the arm has stopped'
            response.success = True
            response.message = self.inspection_message
            return response

    def select_inspection_target(self, request, response):
        with self.lock:
            if not self._arm_available() or self.inspection['state'] in ('RUNNING', 'CANCELLING'):
                response.message = 'Inspection arm is busy'
                return response
            target = request.server_id.strip()
            parts = target.split('_')
            if len(parts) != 4 or parts[0] != 'rack' or parts[2] != 'server':
                response.message = 'Expected target format rack_<rack>_server_<server>'
                return response
            try:
                rack, server = int(parts[1]), int(parts[3])
            except ValueError:
                response.message = 'Rack and server must be numeric'
                return response
            if rack != 3 or server not in range(1, 5):
                response.message = 'Only rack 3 servers 1 through 4 are available in this Gazebo scene'
                return response
            self.inspection_target = target
            self.inspection_message = f'Selected {target}; ready for inspection'
            response.success = True
            response.message = self.inspection_message
            self._publish()
            return response

    def _inspect(self):
        node = None
        report = None
        state = 'COMPLETE'
        try:
            node = MaintenanceCoordinator(parameter_overrides=[
                Parameter('execute', value=True), Parameter('use_sim_time', value=True),
                Parameter('target_server_id', value=self.inspection_target)],
                cancel_requested=self.cancelled.is_set)
            report = node.scan(node.move_to_perception_pose(), require_readings=True)
            readings = ', '.join(f"{d['component']}: {d['color']}" for d in report['detections'])
            message = f"Marker {report['aruco_id']} observed · {readings}"
        except Exception as error:
            state = 'INCONCLUSIVE' if isinstance(error, TimeoutError) else 'FAILED'
            message = str(error)
            if node is not None and not self._stop_motion(node):
                state = 'RECOVERY_REQUIRED'
                with self.lock:
                    self._update('RECOVERY_REQUIRED', 'RECOVERY_REQUIRED', 'Inspection stop unconfirmed')
        finally:
            if node is not None:
                node.destroy_node()
        with self.lock:
            if self.cancelled.is_set() and state != 'RECOVERY_REQUIRED':
                state, message, report = 'CANCELLED', 'Inspection cancelled', None
            self.inspection.update(state=state, report=report)
            self.inspection_message = message

    def _publish(self):
        self.status_pub.publish(String(data=self._status()))
        self.stage_pub.publish(String(data=self.stage))

    def _update(self, state, stage, message):
        # Call while holding lock so polling cannot see a partial transition.
        self.state, self.stage, self.message = state, stage, message
        if rclpy.ok():
            self._publish()

    def heartbeat(self):
        with self.lock:
            self._publish()

    def get_status(self, request, response):
        with self.lock:
            response.success = True
            response.message = self._status()
        return response

    def prepare(self, request, response):
        with self.lock:
            if request.bay_id != self.bay_id or request.job_id:
                response.message = f'Prepare requires bay {self.bay_id} and an empty job_id'
                return response
            if self.manual_move or (self.worker is not None and self.worker.is_alive()):
                response.message = 'Another arm job is already active'
                return response
            if self.state in ('COMPLETE', 'RECOVERY_REQUIRED'):
                response.message = 'Inspect the arm and bay before restarting the HDD simulation'
                return response
            if not self._bay_ready():
                response.message = 'The selected bay must report fresh LATCHED and CLEAR feedback'
                return response
            self.job_id = uuid4().hex
            self.approved.clear()
            self.cancelled.clear()
            self.worker = Thread(target=self._run, name='hdd-removal')
            if self.inspection_enabled:
                self._update('PREPARING', 'PERCEPTION_POSE', 'Verifying or moving to perception pose')
            else:
                self._update('PREPARING', 'PLAN_PREPRESS', 'Planning the approach without arm motion')
            self.worker.start()
            response.success = True
            response.message = self.message
            response.job_id = self.job_id
            return response

    def approve(self, request, response):
        with self.lock:
            if request.bay_id != self.bay_id or not request.job_id or request.job_id != self.job_id:
                response.message = 'Approval must match the current job ID and bay'
                return response
            if self.state != 'AWAITING_APPROVAL' or time.monotonic() >= self.approval_deadline:
                response.message = 'This plan is not awaiting approval or has expired'
                return response
            if not self._bay_ready():
                response.message = 'Approval requires a clear, latched bay with fresh feedback'
                return response
            self._update('RUNNING', 'PREPRESS', 'Approval accepted; verifying the target again')
            self.approved.set()
            response.success = True
            response.message = self.message
            response.job_id = self.job_id
            return response

    def cancel(self, request, response):
        with self.lock:
            if request.bay_id != self.bay_id or not request.job_id or request.job_id != self.job_id:
                response.message = 'Cancel must match the current job ID and bay'
                return response
            if self.state not in ('PREPARING', 'AWAITING_APPROVAL', 'RUNNING', 'CANCELLING'):
                response.message = 'This job is no longer active'
                return response
            self.cancelled.set()
            self._update('CANCELLING', self.stage, 'Waiting for the job to stop')
            response.success = True
            response.message = self.message
            response.job_id = self.job_id
            return response

    def _await_approval(self, node):
        with self.lock:
            if self.cancelled.is_set():
                return False
            self.approval_deadline = time.monotonic() + self.approval_timeout
            self._update('AWAITING_APPROVAL', 'AWAITING_APPROVAL',
                         'Review /display_planned_path in RViz before approving')
        node.until(self.approved.is_set, self.approval_timeout, 'Approval expired')
        return True

    def _grasp_progress(self, stage):
        with self.lock:
            if not self.cancelled.is_set():
                self._update('RUNNING', stage, f'Grasp: {stage}')

    def _run_stage(self, node_type, **options):
        parameters = [Parameter('bay_id', value=self.bay_id), Parameter('use_sim_time', value=True)]
        if node_type is Prepress:
            parameters.extend([Parameter('press', value=True), Parameter('execute', value=True)])
        node = node_type(parameter_overrides=parameters, cancel_requested=self.cancelled.is_set,
                         **options)
        try:
            if node_type is Prepress:
                node.run(confirm_plan=lambda: self._await_approval(node))
            else:
                node.run()
        except Exception as error:
            if not self._stop_motion(node):
                raise RuntimeError(f'{error}; MoveIt stop could not be confirmed') from error
            raise
        finally:
            node.destroy_node()

    @staticmethod
    def _stop_motion(node):
        # Cancellation may arrive before MoveIt returns a goal handle. Keep
        # spinning the stage node until rejection or a terminal result.
        if not rclpy.ok():
            return False
        goal = node.motion.active
        pending = node.motion.pending_goal
        if pending is not None:
            rclpy.spin_until_future_complete(node, pending, timeout_sec=5.0)
            if not pending.done() or pending.exception() is not None:
                return False
            goal = pending.result()
            node.motion.pending_goal = None
        if goal is None or not goal.accepted:
            return True
        result = goal.get_result_async()
        goal.cancel_goal_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=10.0)
        return result.done() and result.exception() is None and result.result().status in (
            GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED)

    def _run(self):
        try:
            if self.inspection_enabled:
                node = MaintenanceCoordinator(parameter_overrides=[
                    Parameter('execute', value=True), Parameter('use_sim_time', value=True),
                    Parameter('target_server_id', value=self.inspection_target)],
                    cancel_requested=self.cancelled.is_set)
                try:
                    node.move_to_perception_pose()
                except Exception:
                    if not self._stop_motion(node):
                        with self.lock:
                            self._update('RECOVERY_REQUIRED', 'RECOVERY_REQUIRED',
                                         'Could not confirm the arm stopped during perception positioning')
                    raise
                finally:
                    node.destroy_node()
                with self.lock:
                    if self.cancelled.is_set():
                        raise RuntimeError('Cancel requested')
                    self._update('PREPARING', 'ACQUIRE_BAY',
                                 f'Perception pose verified; acquiring fresh camera evidence for bay {self.bay_id}')
            self._run_stage(Prepress)
            with self.lock:
                if self.cancelled.is_set():
                    raise RuntimeError('Cancel requested')
                if not self.approved.is_set():
                    raise RuntimeError('Prepress finished without approval')
                # Prepress returns only after verified withdrawal and EJECTED;
                # Grasp also checks the same bay before any gripper motion.
                self._update('RUNNING', 'EJECTED', 'Gazebo confirmed carrier ejection; starting post-ejection grasp')
            self._run_stage(Grasp, on_state=self._grasp_progress)
            with self.lock:
                if self.cancelled.is_set():
                    raise RuntimeError('Cancel requested')
                self._update('COMPLETE', 'COMPLETE', 'Drive placed on AMR deck; retreat complete')
        except Exception as error:
            with self.lock:
                if self.state == 'RECOVERY_REQUIRED' or self.approved.is_set():
                    # After approval, the arm or drive may have moved. Hold
                    # the gripper and leave the bay for operator inspection.
                    state = 'RECOVERY_REQUIRED'
                else:
                    state = 'CANCELLED' if self.cancelled.is_set() else 'FAILED'
                self._update(state, state, str(error))
            self.get_logger().info(f'{state}: {error}')


def main(args=None):
    # Let Ctrl+C reach the finally block while the ROS context can still send
    # cancel requests; shut down the context only after the worker has stopped.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = HddDashboardCoordinator()
    # Stage routines use rclpy's global executor on the worker thread. Keep
    # service callbacks on a separate executor so approval/cancel stay responsive.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    gateway = None
    if node.inspection_enabled:
        gateway = MoveItDashboardGateway(arm_owner=node, parameter_overrides=[
            Parameter('use_sim_time', value=True), Parameter('verify_gazebo_rack_pose', value=True)])
        executor.add_node(gateway)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancelled.set()
        if gateway is not None:
            gateway.stop()
        if node.worker is not None:
            node.worker.join()
        executor.shutdown()
        if gateway is not None:
            gateway.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
