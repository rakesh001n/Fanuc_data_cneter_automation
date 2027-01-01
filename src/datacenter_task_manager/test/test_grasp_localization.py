from collections import deque
from unittest.mock import Mock

import numpy as np
from rclpy.time import Time

from datacenter_task_manager.grasp import Grasp, matches_marker_size


def test_same_id_candidates_are_distinguished_by_their_depth_and_size():
    matrix = np.array([[552., 0., 320.], [0., 552., 240.], [0., 0., 1.]])
    normal = np.array([0., 0., 1.])
    drive = np.array([[149., 333.], [128., 333.], [128., 312.], [149., 312.]])
    panel = np.array([[335., 261.], [363., 261.], [364., 288.], [335., 289.]])
    assert matches_marker_size(drive, matrix, np.array([0., 0., .193]), normal)
    assert not matches_marker_size(panel, matrix, np.array([0., 0., .294]), normal)


def test_capture_waits_for_clock_and_retries_its_stamped_transform():
    stamp = 1_000_000_000
    candidate = (stamp, Mock(), Mock())
    node = Mock(last_stamp=0, pending_faces=deque([candidate]))
    clock = node.get_clock.return_value
    clock.now.side_effect = [
        Time(nanoseconds=stamp - 45_000_000),
        Time(nanoseconds=stamp),
        Time(nanoseconds=stamp + 10_000_000),
    ]
    node.accept_face.side_effect = [False, True]
    Grasp.collect_faces(node)
    assert list(node.pending_faces) == [candidate]
    node.accept_face.assert_not_called()
    Grasp.collect_faces(node)
    assert list(node.pending_faces) == [candidate]
    Grasp.collect_faces(node)
    assert not node.pending_faces
    assert node.accept_face.call_count == 2
