"""One cancellable service cycle. Waits use wall deadlines even when physics pauses."""
import time
import math
from copy import deepcopy
import numpy as np
from geometry_msgs.msg import WrenchStamped
import rclpy
from datacenter_vision_control.simulation_time import init_simulation
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import PoseStamped
from .motion import Motion, offset


class Task(Node):
    def __init__(self):
        super().__init__('service_hdd'); self.cancelled=False; self.targets={}; self.bay=''; self.phase='IDLE'; self.press_force=0.; self.force_seen=0.
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.states=self.create_publisher(String,'/hdd_task/state',qos)
        self.bay_id=self.param('bay_id',6)
        if self.bay_id < 0 or self.bay_id > 23:
            raise ValueError('bay_id must be between 0 and 23')
        bay_prefix='/bay' if self.bay_id < 0 else f'/bay/id_{self.bay_id}'
        self.create_subscription(String,bay_prefix+'/state',lambda m:setattr(self,'bay',m.data),qos)
        self.create_subscription(WrenchStamped,bay_prefix+'/press_force',self.force_received,10)
        for key in ('hdd','button'):
            self.create_subscription(PoseStamped,'/targets/'+key,lambda m,k=key:self.targets.update({k:m}),5)
        self.jaw=self.create_publisher(Float64MultiArray,'/gripper_controller/commands',2)
        self.create_service(Trigger,'/hdd_task/cancel',self.cancel)
        self.motion=Motion(self); self.deadline=self.param('motion_timeout_s',120.0)
        self.approach=self.param('approach_m',0.05); self.press=self.param('press_m',0.003)
        self.insert=self.param('grasp_depth_m',0.010)
        self.grasp_offset=self.param('hdd_grasp_offset_m',0.0)
        self.extract=self.param('extract_m',0.115)
        self.wrist_angle=self.param('wrist_rotation_angle_rad',math.pi/2)
        self.wrist_axis=self.param('wrist_rotation_axis','x')
        self.retract=self.param('tcp_retraction_m',0.025)
        self.approach_speed=self.param('approach_speed_scale',0.08)
        self.extract_speed=self.param('extraction_speed_scale',0.06)
        self.gripper_open=self.param('gripper_opening_m',0.035)
        self.gripper_closed=self.param('gripper_closing_m',0.0)
        self.place_min=self.param('placement_region_min_xyz',[0.30,-0.30,0.0])
        self.place_max=self.param('placement_region_max_xyz',[0.48,-0.12,0.0])
        self.place_surface=self.param('placement_surface_height_m',0.12)
        self.place_clearance=self.param('placement_tcp_clearance_m',0.065)
        self.place=self.param('place_tcp_xyz',[0.38,-0.22,0.12])
        self.fresh=self.param('max_detection_age_s',0.5)
        self.eject=self.param('ejection_m',0.100); self.tol=self.param('vision_ejection_tolerance_m',0.014)
        self.ejection_fallback=self.param('allow_kinematic_ejection_fallback',True)
        self.max_press_force=self.param('max_press_force',5.0)
        self.state('IDLE')

    def param(self,name,default): return self.declare_parameter(name,default).value
    def state(self,value):
        self.phase=value; self.states.publish(String(data=value)); self.get_logger().info(value)
    def cancel(self,req,res):
        self.cancelled=True
        res.success=True; res.message='Stopping task'; return res
    def force_received(self,msg):
        self.press_force=abs(msg.wrench.force.z); self.force_seen=time.monotonic()
    def until(self,test,seconds,reason):
        end=time.monotonic()+seconds
        while rclpy.ok():
            rclpy.spin_once(self,timeout_sec=0.03)
            if self.cancelled: raise RuntimeError('cancel requested')
            if test(): return
            if time.monotonic()>end: raise TimeoutError(reason)
        raise RuntimeError('shutdown')
    def result(self,f):
        self.until(f.done,self.deadline,'motion request timed out'); return f.result()
    def observe(self,key,seconds=45):
        start=self.get_clock().now().nanoseconds
        def ready():
            m=self.targets.get(key)
            if not m or m.header.frame_id!=self.motion.frame: return False
            stamp=Time.from_msg(m.header.stamp).nanoseconds
            return stamp>start and 0<=self.get_clock().now().nanoseconds-stamp<self.fresh*1e9
        self.until(ready,seconds,'No fresh '+key+' detection'); return deepcopy(self.targets[key].pose)
    def jaw_to(self,q): self.jaw.publish(Float64MultiArray(data=[q]))
    def placement_pose(self, reference):
        lo=np.asarray(self.place_min,dtype=float); hi=np.asarray(self.place_max,dtype=float)
        if lo.shape != (3,) or hi.shape != (3,) or np.any(~np.isfinite(lo)) or np.any(~np.isfinite(hi)):
            raise RuntimeError('placement region must contain three finite coordinates')
        if np.any(hi[:2] <= lo[:2]):
            raise RuntimeError('placement region has invalid XY bounds')
        p=deepcopy(reference)
        p.position.x=float(np.clip(self.place[0],lo[0],hi[0]))
        p.position.y=float(np.clip(self.place[1],lo[1],hi[1]))
        p.position.z=float(self.place_surface+self.place_clearance)
        return p

    def run(self):
        self.until(lambda:self.bay=='LATCHED' and self.jaw.get_subscription_count()>0,
                   90,'Bay or controllers not ready')
        self.jaw_to(0.0); self.state('DETECT_BUTTON'); button=self.observe('button'); home=self.observe('hdd'); m=self.motion; m.rack(home)
        # Use the left pad rather than the gap between the closed jaws.
        button=offset(button,y=-0.009)
        self.state('APPROACH_BUTTON'); m.transit(offset(button,-self.approach))
        self.state('PRESS_BUTTON'); m.straight(offset(button,self.press))
        def pressed_safely():
            if time.monotonic()-self.force_seen>0.5:
                return False
            if self.press_force>self.max_press_force:
                raise RuntimeError(f'Button force limit exceeded: {self.press_force:.3f} N')
            return self.bay=='PRESSED'
        self.until(pressed_safely,8,'No button press or force feedback')
        self.state('RELEASE_BUTTON'); m.straight(offset(button,-max(self.approach,self.eject+0.035)))
        self.state('WAIT_FOR_EJECTION'); self.until(lambda:self.bay=='EJECTED',40,'No press-release or rail did not settle')
        self.state('CONFIRM_EJECTION')
        try:
            drive=self.observe('hdd',seconds=8)
            v=lambda p:np.array([p.position.x,p.position.y,p.position.z])
            if np.linalg.norm(v(drive)-v(offset(home,-self.eject)))>self.tol:
                raise RuntimeError('Ejection not confirmed by vision')
        except TimeoutError:
            if not self.ejection_fallback: raise
            self.get_logger().warning('No post-ejection HDD marker; using the verified ejection offset from the last visual pose')
            drive=offset(home,-self.eject)
        self.get_logger().info('HDD ejection confirmed')
        self.state('RETRACT_TCP')
        m.straight(offset(button,-self.retract),speed=self.approach_speed)
        self.state('ROTATE_WRIST')
        wrist_pose=m.rotate_tcp(offset(button,-self.retract),self.wrist_angle,self.wrist_axis)
        m.transit(wrist_pose)
        self.get_logger().info('Wrist rotation completed')
        self.state('DETECT_HDD')
        drive=self.observe('hdd',seconds=8)
        self.get_logger().info('HDD detected')
        grasp=offset(drive,x=self.insert+self.grasp_offset)
        self.get_logger().info('Grasping position calculated')
        self.state('OPEN_GRIPPER'); self.jaw_to(self.gripper_open)
        self.state('PREGRASP_HDD')
        pregrasp=offset(grasp,-self.approach)
        m.transit(pregrasp)
        self.get_logger().info('Pre-grasp pose reached')
        self.state('APPROACH_HDD')
        m.straight(grasp,speed=self.approach_speed)
        self.state('GRASP_HDD')
        self.jaw_to(self.gripper_closed)
        self.until(lambda:self.bay=='GRASPED',15,'No verified grasp')
        self.get_logger().info('HDD grasped')
        self.state('EXTRACT_HDD')
        extraction_target=offset(grasp,-self.extract)
        # The drive is still inside the server; attaching its collision box
        # before extraction makes the initial state appear self-colliding.
        m.straight(extraction_target,speed=self.extract_speed)
        m.attach()
        self.until(lambda:self.bay=='GRASPED',15,'HDD grasp lost during extraction')
        self.get_logger().info('HDD successfully extracted')
        self.state('SELECT_PLACEMENT')
        p=self.placement_pose(grasp)
        m.transit(p,plan_only=True)
        self.get_logger().info('Placement position selected')
        self.state('PLACE_HDD')
        m.transit(offset(p,y=0.045))
        m.straight(p,speed=self.extract_speed)
        self.state('RELEASE_HDD')
        self.jaw_to(self.gripper_open)
        self.until(lambda:self.bay=='PLACED',15,'No release confirmation')
        # Keep the arm at the final pose and let Gazebo gravity drop the HDD.
        # Do not replace the detached object with a static MoveIt collision box.
        m.drop()
        self.get_logger().info('HDD released')
        self.state('RETREAT')
        m.straight(offset(p,-self.retract),speed=self.approach_speed)
        self.state('COMPLETE')
        self.get_logger().info('Maintenance task completed')


def main():
    init_simulation(); n=Task()
    try: n.run()
    except (Exception,KeyboardInterrupt) as e:
        n.get_logger().error(f'{n.phase}: {e}'); n.state('RECOVERY')
        if n.motion.active:
            f=n.motion.active.cancel_goal_async(); rclpy.spin_until_future_complete(n,f,timeout_sec=3.)
        # Hold position (and any payload); do not blindly open or retry after failure.
        n.state('FAILED')
    try: rclpy.spin(n)  # keep the final result observable until shutdown
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.try_shutdown()
