import json
from types import SimpleNamespace

import cv2
import numpy as np
from cv_bridge import CvBridge

from datacenter_vision_control.status_light_detector import (
    StatusLightDetector, associate, calibrated_rois, clipped_detection,
    identify, project_panel, resolve_panel_component,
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


def test_power_and_memory_labels_follow_the_tag_relative_symbol_position():
    camera = np.array([[2.5, .3, 300], [.2, -2.5, 240], [.0008, .001, 1.]])

    def image(points):
        return cv2.perspectiveTransform(np.float32([points]), camera)[0]

    corners = image([(-8, 8), (8, 8), (8, -8), (-8, -8)])
    panel, _ = project_panel(corners, 16)
    labels = {3: 'Memory', 5: 'Power'}
    for point, label, expected in [
        ((13.5, 1.4), 3, 'Power'), ((13.3, -7.7), 5, 'Memory'),
    ]:
        x, y = image([point])[0]
        detection = clipped_detection([x-3, y-3, x+3, y+3], .9, label, labels, 640, 480)
        assert resolve_panel_component(detection, panel)
        assert detection['component'] == expected
        assert detection['model_component'] == labels[label]
        assert detection['class_id'] == label
    x, y = image([(13.5, 1.4)])[0]
    broad = clipped_detection([x-3, y-24, x+3, y+24], .9, 3, labels, 640, 480)
    assert not resolve_panel_component(broad, panel)
    x, y = image([(13.5, 8)])[0]  # temperature lamp
    misplaced = clipped_detection([x-3, y-3, x+3, y+3], .9, 5, labels, 640, 480)
    assert not resolve_panel_component(misplaced, panel)


def test_report_separates_red_power_from_green_memory_on_the_same_exposure():
    frame = np.zeros((160, 200, 3), dtype=np.uint8)
    corners = np.float32([[40, 40], [72, 40], [72, 72], [40, 72]])
    # Marker center (56, 56), scale 2 px/mm. Both predictions claim Memory.
    boxes = [[78, 49, 88, 56], [79, 69, 87, 74]]
    frame[49:56, 78:88] = [0, 0, 255]
    frame[69:74, 79:87] = [0, 255, 0]
    predictions = SimpleNamespace(xyxy=boxes, confidence=[.8, .9], class_id=[3, 3])
    reports = []
    detector = SimpleNamespace(
        bridge=CvBridge(), names={209: 'rack_3_server_2'}, black_side_mm=16,
        detect=lambda _: ([corners], np.array([[209]]), []),
        model=SimpleNamespace(predict=lambda *args, **kwargs: predictions),
        target='rack_3_server_2', threshold=.5, labels={3: 'Memory'},
        analyze_indicator_color=lambda *args: StatusLightDetector.analyze_indicator_color(None, *args),
        annotated=SimpleNamespace(publish=lambda _: None),
        results=SimpleNamespace(publish=reports.append),
    )
    message = detector.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
    message.header.stamp.sec = 7
    StatusLightDetector.on_image(detector, message)
    report = json.loads(reports[0].data)
    server, = report['servers']
    assert report['stamp']['sec'] == 7 and server['aruco_id'] == 209
    detections = [(d['component'], d['color'], d['bbox']) for d in server['detections']]
    assert detections[:2] == [
        ('Power', 'RED', boxes[0]), ('Memory', 'GREEN', boxes[1])]
    assert {component for component, _, _ in detections} == {
        'Temp', 'Data', 'Power', 'Memory', 'PCIE',
    }
    assert server['health_summary']['healthy'] == ['Memory']
    assert server['health_summary']['unhealthy'] == ['Power']
    assert set(server['health_summary']['unknown']) == {'Temp', 'Data', 'PCIE'}


def test_status_names_for_both_output_id_conventions():
    from datacenter_vision_control.status_light_detector import load_labels
    expected = ['Data', 'Health', 'Memory', 'PCIE', 'Power', 'Status-light-indication', 'Temp']
    for first in (0, 1):
        labels = load_labels('', first)
        for output_id, name in enumerate(expected, start=first):
            item = clipped_detection([2, 3, 9, 10], .9, output_id, labels, 20, 20)
            assert item['component'] == name and item['class_id'] == output_id
    assert load_labels('') == dict(enumerate(expected, start=1))


def test_calibrated_server_rois_always_include_five_physical_lamps():
    corners = np.float32([[100, 100], [132, 100], [132, 132], [100, 132]])
    rois = calibrated_rois(corners, 16, 640, 480)
    assert [roi['component'] for roi in rois] == [
        'Temp', 'Data', 'Power', 'Memory', 'PCIE',
    ]
    assert all(roi['confidence'] is None for roi in rois)
    assert all(
        roi['bbox'][2] > roi['bbox'][0] and roi['bbox'][3] > roi['bbox'][1]
        for roi in rois
    )

