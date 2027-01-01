import numpy as np
import pytest
from geometry_msgs.msg import Pose, Transform
from scipy.spatial.transform import Rotation

from datacenter_task_manager.motion import offset
from datacenter_task_manager.prepress import stable_face, face_matches
from datacenter_task_manager.prepress import Prepress
from unittest.mock import Mock
from rclpy.time import Time
from tf2_ros import TransformException


def test_perpendicular_tcp_with_horizontal_jaws_and_outward_standoff():
    point = np.array([0.58, 0.03, 0.41])
    inward = np.array([0., 0.8, 0.6])
    face = stable_face([(point, inward)] * 3)
    q = face.orientation
    rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
    assert rot.apply([1, 0, 0]) == pytest.approx(inward)
    assert rot.apply([0, 1, 0])[2] == pytest.approx(0.)
    p = offset(face, x=-0.05).position
    assert [p.x, p.y, p.z] == pytest.approx(point - 0.05 * inward)


def test_target_jumps_and_flipped_normals_rejected():
    sample = ([0.5, 0., 0.4], [1., 0., 0.])
    assert stable_face([sample, sample, ([0.5, 0.044, 0.4], sample[1])]) is None
    assert stable_face([sample, sample, (sample[0], [-1., 0., 0.])]) is None


def test_revalidation_ignores_clearance_roll_but_rejects_new_vision_pose():
    original = stable_face([([0.5, 0., 0.4], [1., 0., 0.])] * 3)
    assert face_matches(original, original)
    moved = stable_face([([0.51, 0., 0.4], [1., 0., 0.])] * 3)
    assert not face_matches(original, moved)


def test_pose_feedback_waits_for_clock_and_delayed_tf():
    node = Mock()
    tick = Time(seconds=11)
    node.get_clock.return_value.now.side_effect = [Time(seconds=10), Time(seconds=10),
                                                  tick, Time(nanoseconds=11_010_000_000)]
    valid = Mock()
    node.tf.lookup_transform.side_effect = [TransformException('TF behind clock'), valid]

    def spin(check, *_):
        assert not check()  # No new simulation tick yet.
        assert not check()  # New tick, but its TF has not arrived.
        assert check()

    node.until.side_effect = spin
    assert Prepress.transform(node, 'crx_base_link', 'grasp_tcp') is valid.transform
    assert [call.args[2] for call in node.tf.lookup_transform.call_args_list] == [tick, tick]


def test_paused_clock_does_not_authorize_press():
    node = Mock()
    node.get_clock.return_value.now.return_value = Time(seconds=10)

    def timeout(check, *_):
        assert not check()
        raise TimeoutError()

    node.until.side_effect = timeout
    with pytest.raises(RuntimeError, match='waiting for /clock'):
        Prepress.transform(node, 'crx_base_link', 'grasp_tcp')
    node.tf.lookup_transform.assert_not_called()


@pytest.mark.parametrize('latched', [True, False])
def test_verified_contact_retracts_before_waiting_for_ejection(latched):
    node = Mock(standoff=0.05, bay_state='LATCHED')
    node.pad_y.return_value = 0.009
    pose = stable_face([([0.5, 0., 0.4], [1., 0., 0.])] * 3)
    goal = offset(pose, x=-.05)
    node.verify_pose.return_value = goal
    node.reached_sweep.return_value = (.05, Mock(clear=True))
    node.wait_for_stop.return_value = pose
    moves = []

    def move(goal, **options):
        moves.append(goal.position.x)
        if 'stop_requested' in options:
            assert options['speed'] in (0.02, 0.05)
            assert not options['stop_requested']()
            node.bay_state = 'PRESSED' if latched else 'CONTACT_STOP'
            assert options['stop_requested']()
        elif latched and goal.position.x < 0.35:
            node.bay_state = 'EJECTED'

    def wait(predicate, seconds, reason):
        if not latched and node.bay_state == 'CONTACT_STOP':
            node.eject_bay()
        if not predicate():
            raise TimeoutError(reason)

    node.motion.straight.side_effect = move
    node.until.side_effect = wait
    node.eject_bay.side_effect = lambda: setattr(node, 'bay_state', 'EJECTED')
    Prepress.press_and_retract(node, pose, goal, 0.009)
    node.wait_for_stop.assert_called_once()
    assert moves == pytest.approx([0.502, 0.25])
    if not latched:
        node.eject_bay.assert_called_once()


def test_no_retraction_if_arm_stop_unconfirmed():
    node = Mock(bay_state='LATCHED')
    node.pad_y.return_value = 0.009
    node.verify_pose.return_value = Pose()
    node.reached_sweep.return_value = (.05, Mock(clear=True))
    node.wait_for_stop.side_effect = TimeoutError('arm still moving')
    pose = stable_face([([0.5, 0., 0.4], [1., 0., 0.])] * 3)
    with pytest.raises(TimeoutError):
        Prepress.press_and_retract(node, pose, offset(pose, x=-0.05), 0.009)
    node.motion.straight.assert_called_once()


def test_clear_nominal_roll_is_skipped_when_moveit_endpoint_is_blocked():
    node = Mock(standoff=.05, roll_deg=0.)
    face = stable_face([([0.5, 0., 0.4], [1., 0., 0.])] * 3)
    node.sweep.return_value = Mock(clear=True)
    first, second = Mock(), Mock()
    node.motion.transit.side_effect = [first, second]
    node.reached_sweep.side_effect = [
        (.05, Mock(clear=False, detail='finger hits drive')),
        (.05, Mock(clear=True)),
    ]
    _, _, plan = Prepress.plan_press_approach(node, face, .044, Mock())
    assert plan is second
    assert node.motion.transit.call_count == 2
    assert all(call.kwargs['plan_only'] for call in node.motion.transit.call_args_list)


def test_blocked_measured_sweep_only_corrects_standoff_and_rechecks():
    node = Mock(standoff=.05, bay_state='LATCHED')
    node.pad_y.return_value = .009
    node.reached_sweep.return_value = (.05, Mock(clear=False, detail='finger hits drive'))
    node.sweep.return_value = Mock(clear=True)
    contact = stable_face([([0.5, 0., 0.4], [1., 0., 0.])] * 3)
    goal = offset(contact, x=-.05)
    with pytest.raises(RuntimeError, match='Reached standoff has no clear finger sweep'):
        Prepress.press_and_retract(node, contact, goal, .009)
    node.motion.straight.assert_called_once_with(goal, speed=.05)
    assert node.reached_sweep.call_count == 2
    node.wait_for_stop.assert_not_called()


@pytest.mark.parametrize('stopped', [True, False])
def test_force_interrupt_cancels_and_requires_action_result(monkeypatch, stopped):
    from action_msgs.msg import GoalStatus
    node = Mock()
    future = Mock()
    future.done.side_effect = [False, stopped]
    future.result.return_value.status = GoalStatus.STATUS_CANCELED
    monkeypatch.setattr('rclpy.spin_until_future_complete', Mock())
    if stopped:
        assert Prepress.execution_result(node, future, lambda: True) is None
    else:
        with pytest.raises(RuntimeError, match='stop not confirmed'):
            Prepress.execution_result(node, future, lambda: True)
    node.motion.active.cancel_goal_async.assert_called_once()
