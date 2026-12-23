"""Pixel-space HDD button and ArUco target selection helpers."""

import math

import cv2
import numpy as np


# HDD rack textures use DICT_4X4_1000 (the generated texture set includes IDs > 49).
ARUCO_DICTIONARY = cv2.aruco.DICT_4X4_1000


def validate_bay_id(bay_id):
    """Return a valid marker ID for this detector, or raise ValueError."""
    if isinstance(bay_id, bool) or not isinstance(bay_id, int) or not 0 <= bay_id <= 23:
        raise ValueError('bay_id must be an integer from 0 to 23')
    return bay_id


def select_hdd_btn(aruco_center, predictions, width, height, threshold,
                   max_left_distance_px=100.0, vertical_tolerance_px=15.0):
    """Select the nearest valid HDD_BTN centre to the left of an ArUco centre."""
    if aruco_center is None:
        return None
    ax, ay = aruco_center
    if not all(math.isfinite(float(v)) for v in (ax, ay)):
        return None
    if not 0 <= ax < width or not 0 <= ay < height:
        return None
    if (not math.isfinite(max_left_distance_px) or max_left_distance_px <= 0
            or not math.isfinite(vertical_tolerance_px) or vertical_tolerance_px < 0):
        return None

    candidates = []
    for item in predictions:
        try:
            score = float(item['confidence'])
            if item['class'] != 'HDD_BTN' or not threshold <= score <= 1.0:
                continue
            cx, cy = float(item['x']), float(item['y'])
        except (KeyError, TypeError, ValueError):
            continue
        if (not math.isfinite(cx) or not math.isfinite(cy)
                or not 0 <= cx < width or not 0 <= cy < height):
            continue
        dx, dy = ax - cx, abs(ay - cy)
        if 0 < dx <= max_left_distance_px and dy <= vertical_tolerance_px:
            candidates.append((cx, cy, dy))
    if not candidates:
        return None
    cx, cy, _ = min(candidates, key=lambda candidate: (-candidate[0], candidate[2]))
    return cx, cy


def find_aruco_center(frame, bay_id, detector, dictionary, parameters):
    """Return the requested marker centre only when exactly one is visible."""
    if detector is not None:
        corners, ids, _ = detector.detectMarkers(frame)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(frame, dictionary, parameters=parameters)
    if ids is None:
        return None
    matches = [i for i, marker_id in enumerate(ids.flatten()) if int(marker_id) == bay_id]
    if len(matches) != 1:
        return None
    marker_corners = corners[matches[0]].reshape(4, 2).astype(float)
    if not np.isfinite(marker_corners).all():
        return None
    return tuple(np.mean(marker_corners, axis=0).tolist()), marker_corners
