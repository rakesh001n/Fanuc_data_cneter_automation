"""One cancellable service cycle. Waits use wall deadlines even when physics pauses."""
import time
from copy import deepcopy
import numpy as np
from geometry_msgs.msg import WrenchStamped
import rclpy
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
        self.create_subscription(String,'/bay/state',lambda m:setattr(self,'bay',m.data),qos)
        self.create_subscription(WrenchStamped,'/bay/press_force',self.force_received,10)
        for key in ('hdd','button'):
            self.create_subscription(PoseStamped,'/targets/'+key,lambda m,k=key:self.targets.update({k:m}),5)
        self.jaw=self.create_publisher(Float64MultiArray,'/gripper_controller/commands',2)
        self.create_service(Trigger,'/hdd_task/cancel',self.cancel)
        self.motion=Motion(self); self.deadline=self.param('motion_timeout_s',120.0)
        self.approach=self.param('approach_m',0.05); self.press=self.param('press_m',0.003)
        self.insert=self.param('grasp_depth_m',0.010); self.extract=self.param('extract_m',0.115)
        self.place=self.param('place_tcp_xyz',[0.38,-0.22,0.12]); self.fresh=self.param('max_detection_age_s',0.5)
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
        self.state('DETECT_HDD')
        try:
            drive=self.observe('hdd',seconds=8)
            v=lambda p:np.array([p.position.x,p.position.y,p.position.z])
            if np.linalg.norm(v(drive)-v(offset(home,-self.eject)))>self.tol:
                raise RuntimeError('Ejection not confirmed by vision')
        except TimeoutError:
            if not self.ejection_fallback: raise
            self.get_logger().warning('No post-ejection HDD marker; using the verified ejection offset from the last visual pose')
            drive=offset(home,-self.eject)
        self.state('APPROACH_HDD'); self.jaw_to(0.035); m.transit(offset(drive,-self.approach)); m.straight(offset(drive,self.insert))
        self.state('GRASP_HDD'); self.jaw_to(0.0); self.until(lambda:self.bay=='GRASPED',15,'No verified grasp'); m.attach()
        self.state('EXTRACT_HDD'); m.straight(offset(drive,-self.extract))
        self.state('PLACE_HDD'); p=deepcopy(drive); p.position.x,p.position.y,p.position.z=self.place
        m.transit(offset(p,y=0.045)); m.straight(p); self.jaw_to(0.035); self.until(lambda:self.bay=='PLACED',15,'No release'); m.placed(p)
        self.state('COMPLETE')


def main():
    rclpy.init(); n=Task()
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
