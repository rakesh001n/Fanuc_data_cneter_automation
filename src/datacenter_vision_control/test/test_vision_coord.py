import math
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from sensor_msgs.msg import CameraInfo

from datacenter_vision_control.vision_coord import VisionCoord, face_normal


@pytest.fixture
def node():
    rclpy.init()
    coord = VisionCoord()
    coord.target_pub = Mock()
    try:
        yield coord
    finally:
        coord.destroy_node()
        rclpy.shutdown()


def observe(node):
    image = node.bridge.cv2_to_imgmsg(np.full((3, 3), 2, dtype=np.float32), '32FC1')
    image.header.frame_id = 'wrist_camera_optical'
    image.header.stamp.sec = 4
    image.header.stamp.nanosec = 123
    node.camera_info_callback(CameraInfo(header=image.header, width=3, height=3,
                                         k=[2., 0., 1., 0., 4., 1., 0., 0., 1.]))
    node.image_callback(image)
    return image


def detect(node):
    center = PointStamped()
    center.point.x = center.point.y = 2.
    node.hdd_center_callback(center)


def set_tf(node, stamp, angle=0., offset=0.):
    tf = TransformStamped()
    tf.header.frame_id = 'crx_base_link'
    tf.header.stamp = stamp
    tf.child_frame_id = 'wrist_camera_optical'
    tf.transform.translation.x = offset
    tf.transform.rotation.z = math.sin(angle / 2)
    tf.transform.rotation.w = math.cos(angle / 2)
    node.tf_buffer.set_transform(tf, 'test')


@pytest.mark.parametrize('angle,offset,expected', [
    (0., 0., [1., 0.5, 2.]),
    (math.pi / 2, 3., [2.5, 1., 2.]),
])
def test_target_at_capture_time(node, angle, offset, expected):
    image = observe(node)
    set_tf(node, image.header.stamp, angle, offset)
    later = type(image.header.stamp)(sec=5)
    set_tf(node, later, offset=10.)
    detect(node)
    node.target_pub.publish.assert_called_once()
    target, = node.target_pub.publish.call_args.args
    assert target.header.frame_id == 'crx_base_link'
    assert target.header.stamp == image.header.stamp
    assert [target.point.x, target.point.y, target.point.z] == pytest.approx(expected)

    # A previous success and a latest TF must not mask extrapolation.
    image.header.stamp.sec = 6
    node.image_callback(image)
    detect(node)
    node.target_pub.publish.assert_called_once()


def test_invalid_measurements(node):
    observe(node)
    depth = node.depth_image
    k = node.k_matrix
    for pixel in ([], [1], [-0.1, 0], [0, 3], [2.9, 1], [np.nan, 0]):
        assert node.get_coord(k, depth, pixel) is None
    for z in (0., -1., np.inf, np.nan):
        depth[0, 0] = z
        assert node.get_coord(k, depth, [0, 0]) is None
    assert node.get_coord(k, depth[:, :, None], [1, 1]) is None
    for focal in (0., -1., np.nan, np.inf):
        k[0, 0] = focal
        assert node.get_coord(k, depth, [1, 1]) is None


def test_tilted_marker_normal_ignores_surrounding_depth():
    k = np.array([[300., 0., 10.], [0., 300., 10.], [0., 0., 1.]])
    corners = np.array([[3., 3.], [17., 3.], [17., 17.], [3., 17.]])
    _, u = np.indices((21, 21))
    normal = np.array([0.6, 0., 0.8])
    depth = 0.4 / (normal[2] + normal[0] * (u - 10) / 300)
    depth[:3] = np.nan
    assert face_normal(depth, corners, k) == pytest.approx(normal)
    assert face_normal(np.zeros_like(depth), corners, k) is None


def test_missing_data_and_tf(node):
    detect(node)
    image = observe(node)
    detect(node)  # No TF.
    node.k_matrix = None
    set_tf(node, image.header.stamp)
    detect(node)
    node.target_pub.publish.assert_not_called()


@pytest.mark.parametrize('invalid', ['frame', 'stamp', 'encoding'])
def test_bad_image_invalidates_previous_depth(node, invalid):
    image = observe(node)
    set_tf(node, image.header.stamp)
    if invalid == 'frame':
        image.header.frame_id = 'wrist_camera_link'
    elif invalid == 'stamp':
        image.header.stamp.sec = image.header.stamp.nanosec = 0
    else:
        image.encoding = 'rgb8'
    node.image_callback(image)
    detect(node)
    node.target_pub.publish.assert_not_called()
