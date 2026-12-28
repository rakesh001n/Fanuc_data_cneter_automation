import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo

from datacenter_task_manager.status_inspection import desired_camera, marker_pose


def test_facing_standoff_from_oblique_image():
    camera = CameraInfo(k=[550., 0., 320., 0., 550., 240., 0., 0., 1.],
                        distortion_model='plumb_bob', d=[0.] * 5)
    square = np.array([[-.008, .008, 0], [.008, .008, 0],
                       [.008, -.008, 0], [-.008, -.008, 0]])
    rotation = np.array([2.9, .1, .2])
    translation = np.array([.03, -.02, .31])
    corners, _ = cv2.projectPoints(square, rotation, translation, np.array(camera.k).reshape(3, 3),
                                   np.array(camera.d))
    marker = marker_pose(corners, .016, camera)
    np.testing.assert_allclose(marker[:3, 3], translation, atol=1e-7)
    np.testing.assert_allclose(marker[:3, :3], cv2.Rodrigues(rotation)[0], atol=1e-6)
    goal = marker @ desired_camera(.25)
    np.testing.assert_allclose(goal[:3, 3] + .25 * goal[:3, 2], translation, atol=1e-7)
    np.testing.assert_allclose(goal[:3, 2], -marker[:3, 2])
