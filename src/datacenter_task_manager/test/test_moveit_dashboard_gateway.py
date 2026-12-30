import json
import math

import pytest
import rclpy
from moveit_msgs.msg import MotionPlanRequest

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
