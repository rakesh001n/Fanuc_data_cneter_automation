"""MoveIt adapter. The caller supplies a spinning node and deadline-aware waits."""
from copy import deepcopy
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath, ApplyPlanningScene, GetPositionIK
from moveit_msgs.msg import (
    Constraints, JointConstraint, CollisionObject, AttachedCollisionObject,
)
from shape_msgs.msg import SolidPrimitive


def offset(p, x=0., y=0., z=0.):
    p=deepcopy(p); q=p.orientation
    delta=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply([x,y,z]); v=p.position
    v.x+=delta[0]; v.y+=delta[1]; v.z+=delta[2]; return p


def box(name, frame, pose, dims):
    obj=CollisionObject(); obj.header.frame_id=frame; obj.id=name; obj.operation=obj.ADD
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=dims)]; obj.primitive_poses=[pose]; return obj


class Motion:
    def __init__(self,n,default_frame='base_link'):
        self.n=n
        self.plan=ActionClient(n,MoveGroup,'/move_action'); self.execute=ActionClient(n,ExecuteTrajectory,'/execute_trajectory')
        self.ik=n.create_client(GetPositionIK,'/compute_ik'); self.cart=n.create_client(GetCartesianPath,'/compute_cartesian_path'); self.scene=n.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.link='grasp_tcp'; self.frame=n.param('planning_frame',default_frame); self.speed=n.param('speed_scale',0.15)
        self.step=n.param('cartesian_step',0.003); self.active=None
        self.pending_goal = None

    def call(self,client,req):
        self.n.until(client.service_is_ready,30,'service unavailable: '+client.srv_name)
        return self.n.result(client.call_async(req))

    def action(self,client,goal, *, stop_requested=None):
        self.n.until(client.server_is_ready,30,'trajectory server unavailable')
        if stop_requested and stop_requested():
            return
        future=client.send_goal_async(goal)
        self.pending_goal = future
        try: self.active=self.n.result(future)
        except Exception:
            future.add_done_callback(self.cancel_late_goal)
            raise
        self.pending_goal = None
        if not self.active.accepted: raise RuntimeError('trajectory rejected')
        future=self.active.get_result_async()
        if stop_requested is not None:
            response=self.n.execution_result(future, stop_requested)
            self.active=None
            if response is None:  # Inward goal canceled and terminal result confirmed.
                return
            result=response.result
        elif client is self.execute and hasattr(self.n, 'execution_result'):
            result=self.n.execution_result(future).result
        else:
            result=self.n.result(future).result
        self.active=None
        if result.error_code.val!=1: raise RuntimeError('MoveIt error '+str(result.error_code.val))
        return result

    def cancel_late_goal(self, future):
        # A supervisor may already have taken ownership of the pending goal.
        if self.pending_goal is future and future.exception() is None:
            goal = future.result()
            if goal is not None and goal.accepted:
                goal.cancel_goal_async()

    def transit(self,p, *, plan_only=False, obstacles=()):
        req=GetPositionIK.Request(); ik=req.ik_request; ik.group_name='arm'; ik.ik_link_name=self.link
        ik.robot_state.is_diff=True; ik.avoid_collisions=True; ik.timeout.sec=1
        ik.pose_stamped=PoseStamped(pose=p); ik.pose_stamped.header.frame_id=self.frame
        sol=self.call(self.ik,req)
        if sol.error_code.val!=1: raise RuntimeError('IK error '+str(sol.error_code.val))
        goal=MoveGroup.Goal(); g=goal.request; g.group_name='arm'; g.pipeline_id='ompl'; g.allowed_planning_time=5.; g.num_planning_attempts=4
        g.start_state.is_diff=True; g.max_velocity_scaling_factor=self.speed; g.max_acceleration_scaling_factor=self.speed
        constraints=Constraints(); js=sol.solution.joint_state
        for j,v in zip(js.name,js.position):
            if j in ['crx_J'+str(i) for i in range(1,7)]:
                constraints.joint_constraints.append(JointConstraint(joint_name=j,position=v,tolerance_above=0.002,tolerance_below=0.002,weight=1.))
        if len(constraints.joint_constraints)!=6: raise RuntimeError('Incomplete IK solution')
        g.goal_constraints=[constraints]
        goal.planning_options.plan_only=plan_only
        if obstacles:
            scene=goal.planning_options.planning_scene_diff
            scene.is_diff=True; scene.robot_state.is_diff=True
            scene.world.collision_objects=list(obstacles)
        return self.action(self.plan,goal)

    def straight(self,p, *, speed=None, stop_requested=None, incremental=False,
                 start=None, max_segment=0.01):
        if incremental:
            if start is None:
                raise ValueError('incremental straight move requires start pose')
            return self.straight_incremental(
                start, p, max_segment=max_segment, speed=speed,
                stop_requested=stop_requested)
        req=GetCartesianPath.Request(); req.header.frame_id=self.frame; req.group_name='arm'; req.link_name=self.link
        req.start_state.is_diff=True; req.waypoints=[p]; req.max_step=self.step; req.revolute_jump_threshold=0.4
        scale=self.speed if speed is None else min(speed,self.speed)
        req.avoid_collisions=True; req.max_velocity_scaling_factor=scale; req.max_acceleration_scaling_factor=scale
        path=self.call(self.cart,req)
        if path.error_code.val!=1 or path.fraction<0.999 or not path.solution.joint_trajectory.points:
            raise RuntimeError(f'Incomplete Cartesian path: {path.fraction:.3f} ({path.error_code.val})')
        goal=ExecuteTrajectory.Goal(); goal.trajectory=path.solution
        self.action(self.execute,goal,stop_requested=stop_requested)

    def straight_incremental(self, start, target, *, max_segment=0.01,
                             speed=None, stop_requested=None):
        """Execute a straight Cartesian move as checked short segments.

        Short segments keep the current controller state synchronized with
        MoveIt during contact-sensitive press and withdrawal motions. Each
        segment still uses collision checking and must have a complete path.
        """
        start_position = np.array([
            start.position.x, start.position.y, start.position.z], dtype=float)
        target_position = np.array([
            target.position.x, target.position.y, target.position.z], dtype=float)
        distance = np.linalg.norm(target_position - start_position)
        count = max(1, int(np.ceil(distance / max_segment)))
        for index in range(1, count + 1):
            if stop_requested and stop_requested():
                return
            waypoint = deepcopy(target)
            position = start_position + (target_position - start_position) * index / count
            waypoint.position.x, waypoint.position.y, waypoint.position.z = \
                map(float, position)
            self.straight(
                waypoint, speed=speed, stop_requested=stop_requested)

    def rotate_tcp(self, p, angle_rad, axis='x'):
        """Return *p* with a relative rotation about a TCP-local axis."""
        axes = {'x': [1., 0., 0.], 'y': [0., 1., 0.], 'z': [0., 0., 1.]}
        if axis not in axes:
            raise ValueError('TCP rotation axis must be x, y, or z')
        result = deepcopy(p)
        current = Rotation.from_quat(
            [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
        rotated = current * Rotation.from_rotvec(np.asarray(axes[axis]) * angle_rad)
        result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = \
            map(float, rotated.as_quat())
        return result

    def update(self,objects=(),attached=()):
        req=ApplyPlanningScene.Request(); req.scene.is_diff=True; req.scene.robot_state.is_diff=True
        req.scene.world.collision_objects=list(objects); req.scene.robot_state.attached_collision_objects=list(attached)
        if not self.call(self.scene,req).success: raise RuntimeError('planning scene update failed')

    def rack(self,p):
        # Front-plane guard on each side of a single open bay, anchored by vision.
        self.update([box('bay_guard_'+str(i),self.frame,offset(p,0.09,0.,d),[0.18,0.4,0.20]) for i,d in enumerate((-0.17,0.17))])

    def attach(self):
        local=Pose(); local.orientation.w=1.; local.position.x=0.06
        obj=box('service_hdd',self.link,local,[0.142,0.0155,0.0805]); a=AttachedCollisionObject(); a.link_name=self.link; a.object=obj
        a.touch_links=['left_finger_link','right_finger_link','gripper_body',self.link]; self.update(attached=[a])

    def placed(self,p):
        a=AttachedCollisionObject(); a.link_name=self.link; a.object.id='service_hdd'; a.object.operation=CollisionObject.REMOVE
        self.update(attached=[a]); self.update([box('service_hdd',self.frame,offset(p,0.06),[0.142,0.0155,0.0805])])

    def drop(self):
        """Release the simulated HDD without replacing it with a static object."""
        a=AttachedCollisionObject(); a.link_name=self.link
        a.object.id='service_hdd'; a.object.operation=CollisionObject.REMOVE
        self.update(attached=[a])
