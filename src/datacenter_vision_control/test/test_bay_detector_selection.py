import numpy as np
import pytest
from unittest.mock import Mock
from std_msgs.msg import Header

from datacenter_vision_control.yolo_detector import BayDetector

from datacenter_vision_control.target_selection import (
    find_aruco_center,
    select_hdd_btn,
    validate_bay_id,
)


def detection(label='HDD_BTN', x=100.0, y=100.0, confidence=0.9):
    return {'class': label, 'x': x, 'y': y, 'confidence': confidence}


def test_center_carries_rgb_capture_header_and_preserves_array_alias():
    detector = Mock()
    header = Header(frame_id='wrist_camera_optical')
    header.stamp.sec = 17
    header.stamp.nanosec = 1234
    BayDetector.publish_hdd_btn_center(detector, (42.5, 21.25), header)
    message, = detector.hdd_btn_center_pub.publish.call_args.args
    assert message.header == header
    assert (message.point.x, message.point.y, message.point.z) == (42.5, 21.25, 0.)
    alias, = detector.hdd_bay_center_pub.publish.call_args.args
    assert list(alias.data) == [42.5, 21.25]


class FakeArucoDetector:
    def __init__(self, ids, corners):
        self.ids = None if ids is None else np.asarray(ids, dtype=np.int32).reshape(-1, 1)
        self.corners = corners

    def detectMarkers(self, _frame):
        return self.corners, self.ids, []


def marker_corners(x):
    return np.asarray([[[x, 90], [x + 20, 90], [x + 20, 110], [x, 110]]], dtype=float)


def test_finds_requested_aruco_id_and_averages_its_four_corners():
    detector = FakeArucoDetector([7, 12], [marker_corners(10), marker_corners(80)])

    found = find_aruco_center(np.zeros((200, 200, 3), dtype=np.uint8), 12,
                              detector, None, None)

    assert found is not None
    assert found[0] == (90.0, 100.0)


def test_marker_missing_or_ambiguous_returns_none():
    frame = np.zeros((200, 200, 3), dtype=np.uint8)
    assert find_aruco_center(frame, 12, FakeArucoDetector(None, []), None, None) is None
    duplicated = FakeArucoDetector([12, 12], [marker_corners(10), marker_corners(80)])
    assert find_aruco_center(frame, 12, duplicated, None, None) is None


def test_selects_nearest_horizontal_button_and_vertical_tie_break():
    predictions = [detection(x=40, y=101), detection(x=70, y=110), detection(x=70, y=101)]
    assert select_hdd_btn((100, 100), predictions, 200, 200, 0.5) == (70, 101)


def test_rejects_right_side_and_other_rows():
    predictions = [detection(x=110, y=100), detection(x=40, y=120)]
    assert select_hdd_btn((100, 100), predictions, 200, 200, 0.5) is None


def test_missing_marker_or_button_has_no_target():
    assert select_hdd_btn(None, [detection()], 200, 200, 0.5) is None
    assert select_hdd_btn((100, 100), [], 200, 200, 0.5) is None


@pytest.mark.parametrize('bay_id', [0, 6, 12, 23])
def test_accepts_marker_ids_inclusive_range(bay_id):
    assert validate_bay_id(bay_id) == bay_id


@pytest.mark.parametrize('bay_id', [-1, 24, 12.0, True, '12'])
def test_rejects_invalid_marker_ids(bay_id):
    with pytest.raises(ValueError):
        validate_bay_id(bay_id)


def test_ignores_non_hdd_btn_and_invalid_coordinates_or_confidence():
    predictions = [
        detection(label='HDD', x=90),
        detection(x=float('nan')),
        detection(x=200),
        detection(confidence=float('nan')),
        detection(confidence=0.1),
    ]
    assert select_hdd_btn((100, 100), predictions, 200, 200, 0.5) is None
