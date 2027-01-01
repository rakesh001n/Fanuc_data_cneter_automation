import json
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MotionPlanRequest, MoveItErrorCodes
from rclpy.parameter import Parameter
from rclpy.task import Future

from datacenter_task_manager.moveit_dashboard_gateway import (
    ARM_JOINTS,
    MoveItDashboardGateway,
    decode_command,
    configure_motion_speed,
    parse_named_targets,
    parse_robot_limits,
)


def test_gateway_can_read_local_parameters_after_creating_moveit_client():
    rclpy.init()
    gateway = MoveItDashboardGateway()
    try:
        assert gateway.get_parameter('joint_state_timeout_s').value == 2.0
    finally:
        gateway.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('execution_times_out', [False, True])
def test_delayed_goal_stays_tracked_without_resending(monkeypatch, execution_times_out):
    rclpy.init()
    gateway = MoveItDashboardGateway(parameter_overrides=[
        Parameter('goal_acceptance_timeout_s', value=0.001),
        Parameter('action_timeout_s', value=0.001),
    ])
    try:
        acceptance, result = Future(), Future()
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = result
        result_message = SimpleNamespace(
            status=GoalStatus.STATUS_CANCELED if execution_times_out else GoalStatus.STATUS_SUCCEEDED,
            result=SimpleNamespace(error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS)),
        )
        client = Mock()
        client.send_goal_async.return_value = acceptance
        monkeypatch.setattr(gateway, '_move_group', client)
        progress = []

        def publish(request_id, state, message):
            if 'slow to acknowledge' in message:
                assert gateway._goal_outstanding
                progress.append('acceptance delayed')
                acceptance.set_result(handle)
                if not execution_times_out:
                    result.set_result(result_message)
            elif 'execution timed out' in message:
                assert gateway._goal_outstanding
                progress.append('execution delayed')
                handle.cancel_goal_async.assert_called_once_with()
                result.set_result(result_message)

        monkeypatch.setattr(gateway, '_publish_status', publish)
        positions = dict.fromkeys(ARM_JOINTS, 0.0)
        if execution_times_out:
            with pytest.raises(RuntimeError, match='confirmed the arm goal was canceled'):
                gateway._send_move_group_goal('delayed', positions, 1)
            assert progress == ['acceptance delayed', 'execution delayed']
        else:
            assert gateway._send_move_group_goal('delayed', positions, 1) is result_message
            assert progress == ['acceptance delayed']
            handle.cancel_goal_async.assert_not_called()
        client.send_goal_async.assert_called_once()
        assert not gateway._goal_outstanding
    finally:
        gateway.destroy_node()
        rclpy.shutdown()


def command(**overrides):
    value = {
        'request_id': 'test-command-1',
        'target_name': 'joint_target',
        'joint_names': list(ARM_JOINTS),
        'positions': [0.0] * len(ARM_JOINTS),
    }
    value.update(overrides)
    return value


def test_decode_command_canonicalizes_joint_order():
    names = list(reversed(ARM_JOINTS))
    request_id, target_name, positions, speed = decode_command(
        json.dumps(command(
            joint_names=names,
            positions=[float(index) for index in range(6)],
        ))
    )
    assert request_id == 'test-command-1'
    assert speed == 1
    assert target_name == 'joint_target'
    assert tuple(positions) == ARM_JOINTS
    assert positions[ARM_JOINTS[0]] == 5.0


@pytest.mark.parametrize('raw', [
    '{',
    '[]',
    json.dumps(command(positions=[0.0] * 5)),
    json.dumps(command(positions=[0.0, 0.0, 0.0, 0.0, 0.0, math.inf])),
    json.dumps(command(joint_names=['crx_J1'] * 6)),
    json.dumps(command(speed_multiplier=True)),
    json.dumps(command(speed_multiplier=8)),
])
def test_decode_command_rejects_malformed_targets(raw):
    with pytest.raises(ValueError):
        decode_command(raw)


@pytest.mark.parametrize('speed,scale,attempts', [(0.5, .075, 4), (1, .15, 4), (2, .3, 2), (4, .6, 1)])
def test_speed_applies_to_moveit_request_with_operator_caps(speed, scale, attempts):
    request = MotionPlanRequest()
    configure_motion_speed(request, speed, .6, .2)
    assert request.max_velocity_scaling_factor == scale
    assert request.max_acceleration_scaling_factor == min(scale, .2)
    assert request.num_planning_attempts == attempts


def test_parse_robot_limits_and_saved_poses():
    robot = '<robot>' + ''.join(
        f'<joint name="{name}" type="revolute">'
        '<limit lower="-2.0" upper="2.0" /></joint>'
        for name in ARM_JOINTS
    ) + '</robot>'
    semantic = '<robot>' + ''.join(
        f'<group_state name="{pose}" group="arm">'
        + ''.join(f'<joint name="{name}" value="0.25" />' for name in ARM_JOINTS)
        + '</group_state>'
        for pose in ('Home', 'perception_pose')
    ) + '</robot>'
    limits = parse_robot_limits(robot)
    poses = parse_named_targets(semantic)
    assert limits['crx_J1'] == (-2.0, 2.0)
    assert poses['Home']['crx_J6'] == 0.25
    assert poses['perception_pose']['crx_J1'] == 0.25
