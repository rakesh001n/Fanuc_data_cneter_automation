import cv2
import numpy as np

from datacenter_vision_control.status_light_detector import (
    associate, clipped_detection, identify, project_panel,
)


def test_stacked_chassis_in_perspective():
    # Known planar camera projection of a pair of tags spaced 50 mm apart.
    camera = np.array([[3, .2, 240], [.3, -3, 280], [.0008, -.001, 1.]])

    def image(points):
        return cv2.perspectiveTransform(np.float32([points]), camera)[0]

    panels = {}
    for slot in range(2):
        center = slot * 50
        corners = image([(-8, center+8), (8, center+8), (8, center-8), (-8, center-8)])
        panels[slot], _ = project_panel(corners, 16)
    for slot in range(2):
        x, y = image([(25, slot*50)])[0]
        detection = clipped_detection([x-3, y-3, x+3, y+3], .9, 4, {}, 640, 480)
        assert associate(detection, panels) == slot
        assert associate(detection, {1-slot: panels[1-slot]}) is None
        assert associate(detection, {0: panels[slot], 1: panels[slot]}) is None


def test_marker_visibility_and_dictionaries():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        detect = cv2.aruco.ArucoDetector(dictionary).detectMarkers
    else:
        detect = lambda frame: cv2.aruco.detectMarkers(frame, dictionary)
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    frame = np.full((400, 400), 255, np.uint8)
    names = {209: 'rack_3_server_2', 210: 'rack_3_server_3'}
    assert identify(frame, detect, names, 16) == ({}, {})
    frame[130:210, 30:110] = generate(dictionary, 209, 80)
    frame[20:100, 30:110] = generate(dictionary, 210, 80)
    frame[250:330, 30:110] = generate(dictionary, 19, 80)
    hdd = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
    frame[250:330, 230:310] = generate(hdd, 23, 80)
    assert set(identify(frame, detect, names, 16)[0]) == set(names.values())
    frame[20:75] = 255
    assert set(identify(frame, detect, names, 16)[0]) == {names[209]}


def test_partial_and_empty_boxes():
    item = clipped_detection([-5, 4, 3.4, 100], .8, 2, {}, 20, 10)
    assert item['bbox'] == [0, 4, 4, 10]
    assert item['component'] is None
    assert clipped_detection([-5, 4, -1, 7], .8, 2, {}, 20, 10) is None
def test_status_names_for_both_output_id_conventions():
    from datacenter_vision_control.status_light_detector import load_labels
    expected = ['Data', 'Health', 'Memory', 'PCIE', 'Power', 'Status-light-indication', 'Temp']
    for first in (0, 1):
        labels = load_labels('', first)
        for output_id, name in enumerate(expected, start=first):
            item = clipped_detection([2, 3, 9, 10], .9, output_id, labels, 20, 20)
            assert item['component'] == name and item['class_id'] == output_id
    assert load_labels('') == dict(enumerate(expected, start=1))

