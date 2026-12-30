"""Registered RGB-D target poses: +X into the drive, +Y up (jaw axis)."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import message_filters
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from cv_bridge import CvBridge
from Dell_description.button_markers import CELL, marker_id
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import Buffer, TransformListener, TransformException


def marker(hsv, depth, K, hue):
    mask = cv2.inRange(hsv, (hue-8, 110, 90), (hue+8, 255, 255))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    candidates = [c for c in contours if cv2.contourArea(c) >= 12]
    if len(candidates) != 1:
        return None
    region = np.zeros_like(mask)
    cv2.drawContours(region, candidates, -1, 255, -1)
    v,u = np.nonzero(cv2.erode(region, np.ones((3,3), np.uint8)) & mask)
    z = depth[v,u]; ok = np.isfinite(z) & (z>0.035) & (z<2.5)
    if ok.sum()<8: return None
    u,v,z = u[ok],v[ok],z[ok]
    valid = abs(z-np.median(z)) < 0.008
    if valid.sum()<8: return None
    u,v,z = u[valid],v[valid],z[valid]
    points = np.column_stack(((u-K[2])*z/K[0], (v-K[5])*z/K[4], z))
    center = np.median(points, axis=0)
    _,s,V = np.linalg.svd(points-center, full_matrices=False)
    if s[1]<0.001 or s[2]>0.25*s[1]: return None
    normal = V[-1] if V[-1,2]>0 else -V[-1]
    if normal[2]<0.7: return None
    return center, normal


class Vision(Node):
    def __init__(self):
        super().__init__('bay_vision'); self.bridge=CvBridge(); self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.frame=self.declare_parameter('planning_frame','base_link').value
        self.target_slot=self.declare_parameter('target_slot','slot_01_bay_1').value
        self.marker_size=float(self.declare_parameter('aruco_marker_size_m',6*CELL).value)
        self.marker_ids = {
            f'{prefix}_{kind}_{button}': marker_id(3, unit, button)
            for unit, prefix in enumerate(('rack', 'slot_01', 'slot_02', 'slot_03'))
            for kind in ('bay', 'hdd')
            for button in range(1, 7)
        }
        self.pubs={key:self.create_publisher(PoseStamped,'/targets/'+key,5) for key in ('button','hdd')}
        self.marker_pub=self.create_publisher(PoseStamped,'/targets/bay_marker',5)
        self.marker_id_pub=self.create_publisher(Int32,'/targets/bay_marker_id',5)
        self.inputs=[message_filters.Subscriber(self,typ,topic,qos_profile=qos_profile_sensor_data) for typ,topic in
                     [(Image,'/bay/image_raw'),(Image,'/bay/depth/image_raw'),(CameraInfo,'/bay/camera_info')]]
        self.sync=message_filters.ApproximateTimeSynchronizer(self.inputs,5,0.015); self.sync.registerCallback(self.image)

    def image(self,rgb,d,info):
        if not (rgb.header.frame_id==d.header.frame_id==info.header.frame_id and rgb.width==d.width==info.width and rgb.height==d.height==info.height): return
        try: tr=self.tf.lookup_transform(self.frame,rgb.header.frame_id,Time.from_msg(rgb.header.stamp)).transform
        except TransformException: return
        if d.encoding not in ('16UC1','32FC1'): return
        depth=self.bridge.imgmsg_to_cv2(d).astype(float)*(0.001 if d.encoding=='16UC1' else 1.)
        hsv=cv2.cvtColor(self.bridge.imgmsg_to_cv2(rgb,'bgr8'),cv2.COLOR_BGR2HSV)
        q=tr.rotation; rot=Rotation.from_quat([q.x,q.y,q.z,q.w]); t=tr.translation
        self.publish_bay_marker(self.bridge.imgmsg_to_cv2(rgb,'bgr8'), info, rgb.header.stamp, rot, t)
        for key,hue in [('button',150),('hdd',30)]:
            hit=marker(hsv,depth,info.k,hue)
            if hit is None: continue
            p=rot.apply(hit[0])+[t.x,t.y,t.z]; x=rot.apply(hit[1]); z=np.cross(x,[0.,0.,1.]); z/=np.linalg.norm(z); y=np.cross(z,x)
            quat=Rotation.from_matrix(np.column_stack((x,y,z))).as_quat()
            m=PoseStamped(); m.header.frame_id=self.frame; m.header.stamp=rgb.header.stamp
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,p)
            m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=map(float,quat)
            self.pubs[key].publish(m)

    def publish_bay_marker(self, image, info, stamp, camera_rotation, camera_translation):
        marker_id=self.marker_ids.get(self.target_slot)
        if marker_id is None: return
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            parameters=cv2.aruco.DetectorParameters()
        else:
            parameters=cv2.aruco.DetectorParameters_create()
        if hasattr(cv2.aruco, 'ArucoDetector'):
            corners, ids, _=cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers(image)
        else:
            corners, ids, _=cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)
        if ids is None: return
        matches=[i for i, value in enumerate(ids.flatten()) if int(value)==marker_id]
        if len(matches)!=1: return
        camera_matrix=np.asarray(info.k,dtype=np.float64).reshape(3,3)
        distortion=np.asarray(info.d,dtype=np.float64)
        image_corners=corners[matches[0]].reshape(4,2).astype(np.float64)
        if hasattr(cv2.aruco, 'estimatePoseSingleMarkers'):
            rvecs,tvecs,_=cv2.aruco.estimatePoseSingleMarkers(
                [corners[matches[0]]],self.marker_size,camera_matrix,distortion)
            rvec,tvec=rvecs[0,0],tvecs[0,0]
        else:
            half=self.marker_size/2.0
            object_corners=np.array([
                [-half, half, 0.0], [half, half, 0.0],
                [half, -half, 0.0], [-half, -half, 0.0]], dtype=np.float64)
            valid,rvec,tvec=cv2.solvePnP(object_corners,image_corners,camera_matrix,distortion,
                                         flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not valid: return
            rvec,tvec=rvec.reshape(3),tvec.reshape(3)
        marker_position=camera_rotation.apply(tvec)+np.array([
            camera_translation.x,camera_translation.y,camera_translation.z])
        marker_rotation=camera_rotation*Rotation.from_rotvec(rvec)
        pose=PoseStamped(); pose.header.frame_id=self.frame; pose.header.stamp=stamp
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,marker_position)
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,marker_rotation.as_quat())
        self.marker_pub.publish(pose)
        marker_message=Int32(); marker_message.data=marker_id; self.marker_id_pub.publish(marker_message)


def main():
    init_simulation(); node=Vision()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.try_shutdown()
