#!/usr/bin/env python3
"""Parallel bolt assembly: cuRobo transfers, physical grasps, reduced helical threads."""
import json
import sys
import traceback
import time
import torch
from scipy.spatial.transform import Rotation
from curobo.types import JointState, GoalToolPose, Pose
from curobo.scene import Scene
from scene_model import active_waypoints
from motion_segments import join_segments
import numpy as np
import mujoco as mj
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from parallel_pick_place import ParallelPickPlace
from scene_model import arm_names, rotation


class Assembly(ParallelPickPlace):
    def __init__(self):
        super().__init__()
        self.report.update(mode='parallel_bolt_assembly',
            thread_model='reduced helical constraint: depth = pitch * rotation / (2*pi); not resolved thread contact',
            physics_grasp='contact and friction; thread weld joins bolt to helical guide only after alignment and bilateral finger contact',
            pitch_m=.004, insertion_depth_m=.020, commanded_turns=5)
        self.assembly_state = None
        self.create_subscription(String, 'assembly/status', self.on_assembly, 10)
        self.thread_clients = {key: self.create_client(Trigger, 'assembly/'+key) for key in ('engage','start','stop')}
        self.report['assembly_cycles'] = []
        self.report['motion_strategy'] = 'joined_approach_transfer; vertical_extraction; no_intermediate_home; CUDA_graphs'
        self.gripper_settle_s = .05
        self.grippers_open = None
        self.home_tcp_goals={side:self.scene.tcp(side)[0].tolist() for side in ('left','right')}
        self.cartesian_prepare_seconds = 0.
        m=self.scene.model
        self.arm_addresses=np.array([m.jnt_qposadr[m.joint(n).id] for n in self.scene.arm_joint_names])
        self.ik_cache={}
        for side in ('left','right'):
            js=[m.joint(n).id for n in arm_names(side)]
            self.ik_cache[side]=(m.site(side+'_gripper_pinch').id,
                np.array([m.jnt_qposadr[j] for j in js]),np.array([m.jnt_dofadr[j] for j in js]))
        self.report['motion_speed_scale'] = self.motion_speed_scale
        self.report['joint_controller'] = self.declare_parameter('controller_label', 'smc').value
        self.offline_plots = self.declare_parameter('offline_plots', False).value
        self.keep_latest_only = self.declare_parameter('keep_latest_only', True).value

    def on_assembly(self, msg):
        self.assembly_state = json.loads(msg.data)

    def service(self, name):
        client = self.thread_clients[name]
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('Missing assembly service: '+name)
        response = self.wait_future(client.call_async(Trigger.Request()), 10)
        if not response.success:
            raise RuntimeError(name+': '+response.message)
        self.get_logger().info(response.message)

    def command_grippers(self, opening):
        requested=bool(opening)
        if self.grippers_open is requested:
            return
        super().command_grippers(opening)
        self.grippers_open=requested

    def phase(self, text):
        # Publish phase without adding a fixed artificial pause at every transition.
        self.phase_publisher.publish(String(data=f'pair{self.pair_index}/{text}'))
        self.get_logger().info(f'pair{self.pair_index}/{text}')

    def cartesian_path(self, depth, duration, start=None, final_positions=None):
        """Local IK uses only kinematics/Jacobians, never the dynamics solver."""
        begin=time.monotonic()
        m,d=self.scene.model,self.scene.data
        names=list(self.planner.joint_names)
        addresses=np.array([m.jnt_qposadr[m.joint(n).id] for n in names])
        if start is None:
            self.synchronize_scene()
        else:
            d.qpos[addresses]=start
            mj.mj_kinematics(m,d)
        starts={side:self.scene.tcp(side) for side in ('left','right')}
        ends={side:(np.asarray(final_positions[side]) if final_positions is not None else
                    p-np.array([0,0,depth])) for side,(p,_) in starts.items()}
        rotations={side:rotation(q) for side,(_,q) in starts.items()}
        q=[]
        for u in np.linspace(0,1,81):
            blend=u*u*(3-2*u)
            for side in ('left','right'):
                goal=starts[side][0]+(ends[side]-starts[side][0])*blend
                sid,qp,dofs=self.ik_cache[side]
                for _ in range(25):
                    mj.mj_kinematics(m,d);mj.mj_comPos(m,d)
                    err_p=goal-d.site_xpos[sid]
                    err_r=(rotations[side]*Rotation.from_matrix(d.site_xmat[sid].reshape(3,3)).inv()).as_rotvec()
                    err=np.r_[err_p,err_r]
                    if np.linalg.norm(err)<2e-7:break
                    jp,jr=np.zeros((3,m.nv)),np.zeros((3,m.nv))
                    mj.mj_jacSite(m,d,jp,jr,sid)
                    jac=np.vstack([jp[:,dofs],jr[:,dofs]])
                    dq=jac.T@np.linalg.solve(jac@jac.T+1e-7*np.eye(6),err)
                    d.qpos[qp]+=np.clip(dq,-.03,.03)
                else:raise RuntimeError('Cartesian process IK did not converge')
            q.append(d.qpos[addresses].copy())
        self.cartesian_prepare_seconds+=time.monotonic()-begin
        return np.linspace(0,duration/self.motion_speed_scale,len(q)),np.asarray(q)

    def plan_segment(self, goals, start):
        names=list(self.planner.joint_names)
        state=JointState.from_position(torch.tensor([start],device='cuda',dtype=torch.float32),joint_names=names)
        poses={side+'_tcp':Pose(position=torch.tensor([goals[side]],device='cuda',dtype=torch.float32),
                               quaternion=torch.tensor([self.goal_quaternions[side]],device='cuda',dtype=torch.float32))
               for side in ('left','right')}
        result=self.planner.plan_pose(GoalToolPose.from_poses(poses,ordered_tool_frames=self.planner.tool_frames),
                                     state,max_attempts=5)
        if result is None or not bool(result.success.any().item()):
            raise RuntimeError('Coupled route planning failed: '+str(getattr(result,'status',result)))
        q=np.vstack([start,active_waypoints(result.get_interpolated_plan(),names)])
        dt=float(self.planner.trajopt_solver.config.interpolation_dt)/self.motion_speed_scale
        dt*=max(1.,np.max(np.abs(np.diff(q,axis=0)))/dt/(.55*self.motion_speed_scale))
        if len(q)>2:dt*=max(1.,np.sqrt(np.max(np.abs(np.diff(q,n=2,axis=0)))/dt**2/4.))
        return np.arange(len(q))*dt,q

    def execute_segments(self, name, segments, targets, carrying=False, planning_seconds=0., start_spindles=False):
        times,q=join_segments(segments)
        self.synchronize_scene()
        self.phase('checking_'+name)
        validation=self.scene.validate_dual_path(list(self.planner.joint_names),q,self.joints,self.objects,
                                                 targets=targets,carrying=carrying)
        plan_name=f'pair{self.pair_index:02d}_{name}.npz'
        np.savez_compressed(self.output/'plans'/plan_name,time_s=times,q_ref_rad=q,
                            joint_names=np.array(self.planner.joint_names))
        goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=list(self.planner.joint_names)
        for t,row in zip(times,q):
            ns=round(t*1e9)
            goal.trajectory.points.append(JointTrajectoryPoint(positions=row.tolist(),
                time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9)))
        self.phase('executing_'+name)
        started=self.elapsed()
        if start_spindles:self.service('start')
        handle=self.wait_future(self.dual_client.send_goal_async(goal),10)
        if not handle.accepted:raise RuntimeError(name+' trajectory rejected')
        response=self.wait_future(handle.get_result_async(),float(times[-1])+20)
        if response.status!=GoalStatus.STATUS_SUCCEEDED or response.result.error_code!=0:
            raise RuntimeError(name+' failed: '+response.result.error_string)
        self.report['phases'].append({'pair':self.pair_index,'phase':name,'planning_wall_s':planning_seconds,
            'trajectory_sim_seconds':float(times[-1]),'joined_segments':len(segments),
            'execution_wall_start_s':started,'execution_wall_end_s':self.elapsed(),
            'plan':'plans/'+plan_name,**validation})
        self.save_report()

    def prepare_route(self, goals, targets, carrying=False, descent=0., descent_duration=0., final_positions=None):
        self.synchronize_scene()
        world={n:p for n,p in self.objects.items() if n not in targets.values()}
        self.planner.update_world(Scene.create(self.scene.world_config(world)))
        manager=self.planner.trajopt_solver.core.attachment_manager
        state=self.current_state()
        for side in ('left','right'):
            if carrying:
                manager.update(torch.tensor([[0,0,0,.055]],device='cuda',dtype=torch.float32),state,link_name=side+'_tcp')
            else:manager.detach(link_name=side+'_tcp')
        start=state.position.detach().cpu().numpy().reshape(12)
        begin=time.monotonic();segments=[]
        for destination in goals:
            segment=self.plan_segment(destination,start)
            segments.append(segment);start=segment[1][-1]
        if descent:
            segments.append(self.cartesian_path(descent,descent_duration,start=start,final_positions=final_positions))
        return segments,time.monotonic()-begin

    def center_thread_tips(self, pair):
        """Correct only measured residual alignment; never relax the admission guard."""
        for attempt in range(2):
            self.synchronize_scene()
            tips={s:np.asarray(self.objects[n][:3])+rotation(self.objects[n][3:]).apply([0,0,-.045])
                  for s,n,_ in pair}
            delta={s:np.r_[np.asarray(p[:2])-tips[s][:2],0.] for s,_,p in pair}
            if max(np.linalg.norm(v) for v in delta.values())<.0008:return
            goals={s:self.scene.tcp(s)[0]+v for s,v in delta.items()}
            segment=self.cartesian_path(0.,.8,final_positions=goals)
            self.execute_segments('tip_centering_'+str(attempt+1),[segment],self.active_targets,carrying=True)

    def run_pair(self, pair):
        self.synchronize_scene()
        targets={s:n for s,n,_ in pair};self.active_targets=targets
        destinations={s:np.asarray(p) for s,_,p in pair}
        pickups={s:np.asarray(self.objects[n][:3]) for s,n,_ in pair}
        for s,n,p in pair:
            self.report['objects'][n]={'arm':s,'pair':self.pair_index,'initial':pickups[s].tolist(),
                'destination':p,'success':False}
        if self.grippers_open is None and all(self.joints.get(s+'_gripper_right_driver_joint',1)<.02 for s in ('left','right')):
            self.grippers_open=True
        self.command_grippers(.085)
        self.phase('planning_joined_approach')
        segments,elapsed=self.prepare_route([{s:p+[0,0,.15] for s,p in pickups.items()}],targets,
                                            descent=.147,descent_duration=4.,
                                            final_positions={s:p+[0,0,.003] for s,p in pickups.items()})
        self.execute_segments('joined_approach',segments,targets,planning_seconds=elapsed)
        self.command_grippers(0.)
        # One straight extraction replaces separate extract / replan / lift stops.
        segment=self.cartesian_path(-.20,4.)
        self.execute_segments('vertical_extract',[segment],targets,carrying=True)
        self.pump(.04)
        for s,n,_ in pair:
            if self.objects[n][2]<pickups[s][2]+.1:raise RuntimeError('Physical bolt grasp failed: '+n)
            self.report['objects'][n]['lifted']=self.objects[n][:3]
        self.synchronize_scene()
        offsets={s:self.scene.tcp(s)[0]-np.array(self.objects[n][:3]) for s,n,_ in pair}
        entry={s:p+offsets[s] for s,p in destinations.items()}
        self.phase('planning_joined_transfer')
        lane={'left':[-.45,0,1.25],'right':[.45,0,1.25]}
        prealign={s:(p+[0,0,.06]).tolist() for s,p in entry.items()}
        segments,elapsed=self.prepare_route([lane,prealign],targets,carrying=True,descent=.06,descent_duration=3.,
                                            final_positions=entry)
        self.execute_segments('joined_transfer_entry',segments,targets,carrying=True,planning_seconds=elapsed)
        self.center_thread_tips(pair)
        self.phase('engage_threads');self.service('engage')
        segment=self.cartesian_path(.020,32.)
        self.phase('screw_feed_and_rotation')
        try:
            self.execute_segments('thread_feed',[segment],targets,carrying=True,start_spindles=True)
            self.pump(.15);self.verify_threads(pair)
        finally:self.service('stop')
        self.command_grippers(.085)
        segment=self.cartesian_path(-.10,3.)
        self.execute_segments('vertical_retreat',[segment],targets)
        # Continue straight to the next supply position. Home is only the final destination.
        if self.pair_index==len(self.pairs):
            # Stay in pose-planning mode: cuRobo 0.8 cannot reset a captured
            # pose graph into cspace mode. Park at the initial TCP poses instead.
            self.phase('planning_final_park')
            segments,elapsed=self.prepare_route([self.home_tcp_goals],{},carrying=False)
            self.execute_segments('final_park',segments,{},planning_seconds=elapsed)
        self.pump(.04)
        for _,n,p in pair:
            self.check_placement(n,p);self.report['objects'][n]['success']=True
        self.report['assembly_cycles'].append({'pair':self.pair_index,'final_park':self.pair_index==len(self.pairs)})
        self.report['cartesian_prepare_wall_seconds']=self.cartesian_prepare_seconds
        self.save_report()

    def verify_threads(self,pair):
        self.pump(.1)
        state={f['name']:f for f in self.assembly_state['fasteners']}
        for _,name,_ in pair:
            f=state[name]
            depth=f['depth_m'];turns=f['rotation_rad']/(2*np.pi)
            residual=depth-.004*turns
            self.report['objects'][name].update(thread=f,turns=turns,helix_error_m=residual)
            if not f['engaged'] or abs(depth-.02)>.001 or abs(turns-5)>.15 or abs(residual)>.0004:
                raise RuntimeError(f'Thread seating check failed: {name}: depth={depth:.6f}, turns={turns:.4f}')

    def check_placement(self,name,destination):
        point=np.asarray(self.objects[name][:3]); dest=np.asarray(destination)-[0,0,.02]
        xy=float(np.linalg.norm(point[:2]-dest[:2]));z=float(abs(point[2]-dest[2]))
        self.report['objects'][name].update(final=point.tolist(),xy_error_m=xy,z_error_m=z)
        if xy>.006 or z>.004:
            raise RuntimeError(f'Final bolt pose check failed: {name} {point} expected {dest}')

    def finish_recording(self):
        if self.thread_clients['stop'].service_is_ready():
            self.service('stop')
        self.report['run_wall_seconds'] = self.elapsed()
        self.report['final_objects'] = self.objects.copy()
        if not self.stop_client.wait_for_service(timeout_sec=3):
            raise RuntimeError('Recorder finalization service unavailable')
        response = self.wait_future(self.stop_client.call_async(Trigger.Request()), 15)
        if not response.success:
            raise RuntimeError('Could not finalize recording: '+response.message)
        self.report['plot_mode'] = 'live_10_hz'
        self.save_report()
        if self.offline_plots:
            from plot_control_signals import plot_recording
            self.report['recording_summary'] = plot_recording(self.output)
            self.save_report()
        if self.report['success'] and self.keep_latest_only:
            from run_retention import prune_old_runs
            (self.output/'cleanup.json').write_text(json.dumps(prune_old_runs(self.output),indent=2)+'\n')


def rotation_from_matrix(matrix):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(matrix)


def main():
    rclpy.init();node=None;code=0
    try:
        node=Assembly();node.start()
    except Exception as exc:
        traceback.print_exc();code=1
        if node:node.report.update(success=False,error=str(exc));node.save_report()
    finally:
        if node:
            try:node.finish_recording()
            except Exception as exc:
                traceback.print_exc();code=1;node.report.update(success=False,recording_error=str(exc));node.save_report()
            if node.planner is not None:node.planner.destroy()
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return code

if __name__=='__main__':sys.exit(main())
