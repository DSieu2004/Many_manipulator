#!/usr/bin/env python3
"""Cooperative producer/consumer cell: left feeds a physical nest, right installs."""
import json,time,traceback,sys
import numpy as np
import mujoco as mj
import torch
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory,GripperCommand
from std_srvs.srv import Trigger
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint
from curobo.scene import Scene
from scipy.spatial.transform import Rotation
from assembly import Assembly
from scene_model import arm_names,rotation
from motion_segments import join_segments
from cooperative_state import HandoffBuffer


class CooperativeAssembly(Assembly):
    def __init__(self):
        super().__init__()
        self.jobs=[(name,np.asarray(dest)) for pair in self.pairs for _,name,dest in pair]
        limit=self.declare_parameter('job_limit',0).value
        if limit>0:self.jobs=self.jobs[:limit]
        self.buffer=HandoffBuffer();self.held={'left':None,'right':None}
        self.motions={'left':None,'right':None};self.roles={'left':'idle','right':'idle'}
        self.sim_time=0.;self.installing=False;self.sequence=0
        self.handoff=self.scene.data.site_xpos[self.scene.model.site('handoff_bolt_center').id].copy()
        self.left_clear=np.array([-.55,.60,1.25])
        self.arm_columns={s:[list(self.scene.arm_joint_names).index(n) for n in arm_names(s)] for s in ('left','right')}
        self.thread_services={op:self.create_client(Trigger,'assembly/right/'+op) for op in ('engage','start','stop')}
        self.report.update(mode='cooperative_feeder_installer',
                           motion_strategy='independent_arm_actions; physical_one_slot_handoff; feed_next_during_screw',roles={'left':'feeder','right':'installer'},
                           coordination='physical_one_slot_handoff; feeder prefetch overlaps installer screw',
                           cooperative_events=[],tasks=[{'object':n,'destination':p.tolist(),'feeder':'left','installer':'right'} for n,p in self.jobs])
        self.event_path=self.output/'cooperation_events.jsonl'
        self.coop_pub=self.create_publisher(String,'cooperation/status',10)

    def on_joints(self,msg):
        super().on_joints(msg)
        self.sim_time=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def event(self,kind,side='',obj='',**extra):
        item={'event':kind,'arm':side,'object':obj,'sim_time_s':self.sim_time,'wall_time_s':self.elapsed(),
              'left_state':self.roles['left'],'right_state':self.roles['right'],
              'buffer_object':self.buffer.object,'zone_owner':self.buffer.owner,**extra}
        self.report['cooperative_events'].append(item)
        with self.event_path.open('a') as stream:stream.write(json.dumps(item)+'\n')
        self.coop_pub.publish(String(data=json.dumps(item)))

    def phase(self,text):
        if hasattr(self,'roles'):
            text=f'coop/{text}|L:{self.roles["left"]}|R:{self.roles["right"]}'
        self.phase_publisher.publish(String(data=text));self.get_logger().info(text)

    def state(self,side,text,obj=''):
        self.roles[side]=text+(':'+obj if obj else '')
        self.phase(text);self.event(text,side,obj)

    def other(self,side):return 'right' if side=='left' else 'left'

    def side_grip(self,side,opening):
        self.state(side,'open_gripper' if opening else 'close_gripper',self.held[side] or '')
        goal=GripperCommand.Goal();goal.command.position=opening
        handle=self.wait_future(self.grip_clients[side].send_goal_async(goal),5)
        if not handle.accepted:raise RuntimeError(side+' gripper rejected')
        if self.wait_future(handle.get_result_async(),8).status!=GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(side+' gripper failed')
        self.pump(.04)

    def side_thread(self,op):
        client=self.thread_services[op]
        if not client.wait_for_service(timeout_sec=4):raise RuntimeError('Missing installer '+op+' service')
        response=self.wait_future(client.call_async(Trigger.Request()),5)
        if not response.success:raise RuntimeError(op+': '+response.message)
        self.event('thread_'+op,'right',self.held['right'] or '')

    def feedback(self,side,msg):
        motion=self.motions[side]
        if motion is not None:
            f=msg.feedback;stamp=f.header.stamp.sec+f.header.stamp.nanosec*1e-9
            elapsed=f.actual.time_from_start.sec+f.actual.time_from_start.nanosec*1e-9
            motion['start_sim']=stamp-elapsed

    def predicted(self,side,absolute_times):
        motion=self.motions[side]
        if motion is None:
            return np.tile([self.joints[n] for n in arm_names(side)],(len(absolute_times),1))
        relative=np.asarray(absolute_times)-motion['start_sim']
        return np.column_stack([np.interp(relative,motion['times'],motion['q'][:,j]) for j in range(6)])

    def send_side(self,side,name,segments,wait=True,start_spindle=False):
        if self.motions[side] is not None:raise RuntimeError('Arm already has an active motion: '+side)
        times,q=join_segments(segments);self.synchronize_scene()
        names=list(self.scene.arm_joint_names);full=np.tile([self.joints[n] for n in names],(len(times),1))
        full[:,self.arm_columns[side]]=q
        other=self.other(side);full[:,self.arm_columns[other]]=self.predicted(other,self.sim_time+times)
        targets={s:n for s,n in self.held.items() if n}
        # During approach the target is intentionally touched only by this gripper.
        if hasattr(self,'pickup_target') and self.pickup_target.get(side):targets[side]=self.pickup_target[side]
        carrying=any(self.held.values())
        validation=self.scene.validate_dual_path(names,full,self.joints,self.objects,targets=targets,carrying=carrying,
            carried_targets={s:n for s,n in self.held.items() if n})
        if side=='left' and self.installing and validation['min_sampled_arm_clearance_m']<.12:
            raise RuntimeError('Feeder route violates 12 cm rotating-installer clearance margin: '+str(validation))
        self.sequence+=1;filename=f'{self.sequence:03d}_{side}_{name}.npz'
        np.savez_compressed(self.output/'plans'/filename,time_s=times,q_ref_rad=q,joint_names=np.array(arm_names(side)),
                            predicted_full_q_rad=full,predicted_full_joint_names=np.array(names))
        goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=arm_names(side)
        for t,row in zip(times,q):
            ns=round(t*1e9);goal.trajectory.points.append(JointTrajectoryPoint(positions=row.tolist(),
                time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9)))
        self.state(side,name,self.held[side] or self.pickup_target.get(side) or '')
        if start_spindle:self.side_thread('start')
        motion={'times':times,'q':q,'start_sim':self.sim_time,'name':name,'wall_start':self.elapsed(),
                'validation':validation,'plan':'plans/'+filename}
        self.motions[side]=motion
        handle=self.wait_future(self.arm_clients[side].send_goal_async(goal,feedback_callback=lambda msg:self.feedback(side,msg)),5)
        if not handle.accepted:self.motions[side]=None;raise RuntimeError(side+' trajectory rejected: '+name)
        motion['handle']=handle;motion['future']=handle.get_result_async()
        if wait:self.wait_side(side)

    def wait_side(self,side):
        motion=self.motions[side]
        if motion is None:return
        response=self.wait_future(motion['future'],float(motion['times'][-1])+30)
        if response.status!=GoalStatus.STATUS_SUCCEEDED or response.result.error_code!=0:
            raise RuntimeError(side+' '+motion['name']+' failed: '+response.result.error_string)
        self.report['phases'].append({'arm':side,'phase':motion['name'],'plan':motion['plan'],
            'trajectory_sim_seconds':float(motion['times'][-1]),'execution_wall_start_s':motion['wall_start'],
            'execution_wall_end_s':self.elapsed(),
            'execution_sim_start_s':motion['start_sim'],
            'commanded_sim_end_s':motion['start_sim']+float(motion['times'][-1]),**motion['validation']})
        self.motions[side]=None;self.save_report()

    def cartesian_side(self,side,delta=None,final=None,duration=3.,start=None):
        self.synchronize_scene();m,d=self.scene.model,self.scene.data
        names=list(self.planner.joint_names);addresses=[m.jnt_qposadr[m.joint(n).id] for n in names]
        if start is not None:d.qpos[addresses]=start;mj.mj_kinematics(m,d)
        pos,quat=self.scene.tcp(side);target=np.asarray(final) if final is not None else pos+np.asarray(delta)
        sid,qp,dofs=self.ik_cache[side];rot=rotation(quat);q=[]
        for u in np.linspace(0,1,81):
            goal=pos+(target-pos)*u*u*(3-2*u)
            for _ in range(25):
                mj.mj_kinematics(m,d);mj.mj_comPos(m,d)
                err=np.r_[goal-d.site_xpos[sid],(rot*Rotation.from_matrix(d.site_xmat[sid].reshape(3,3)).inv()).as_rotvec()]
                if np.linalg.norm(err)<2e-7:break
                jp,jr=np.zeros((3,m.nv)),np.zeros((3,m.nv));mj.mj_jacSite(m,d,jp,jr,sid)
                jac=np.vstack([jp[:,dofs],jr[:,dofs]])
                d.qpos[qp]+=np.clip(jac.T@np.linalg.solve(jac@jac.T+1e-7*np.eye(6),err),-.03,.03)
            else:raise RuntimeError(side+' process IK failed')
            q.append(d.qpos[qp].copy())
        return np.linspace(0,duration/self.motion_speed_scale,len(q)),np.asarray(q)

    def global_side(self,side,goals,descent_target=None,descent_duration=3.):
        self.synchronize_scene();other=self.other(side)
        world={n:p for n,p in self.objects.items() if n not in [o for o in self.held.values() if o]}
        config=self.scene.world_config(world)
        if self.installing:
            # A solid fixture AABB fills the actual bores and incorrectly rejects
            # the engaged installer. Every combined path is still validated
            # against MuJoCo's actual fixture and bore meshes before execution.
            config['cuboid'].pop('fixture',None)
        self.planner.update_world(Scene.create(config))
        manager=self.planner.trajopt_solver.core.attachment_manager;state=self.current_state()
        for s in ('left','right'):
            if self.held[s] and not (s=='right' and self.installing):
                manager.update(torch.tensor([[0,0,0,.055]],device='cuda',dtype=torch.float32),state,link_name=s+'_tcp')
            else:manager.detach(link_name=s+'_tcp')
        start=state.position.detach().cpu().numpy().reshape(12);hold=self.scene.tcp(other)[0].tolist()
        segments=[]
        for goal in goals:
            self.phase('planning_'+side)
            t,full=self.plan_segment({side:np.asarray(goal).tolist(),other:hold},start)
            # The inactive arm follows its own previously accepted reference, not
            # incidental motions suggested by this coupled optimizer solve.
            segments.append((t,full[:,[list(self.planner.joint_names).index(n) for n in arm_names(side)]]))
            start=full[-1].copy()
            for n in arm_names(other):start[list(self.planner.joint_names).index(n)]=self.joints[n]
        if descent_target is not None:
            segments.append(self.cartesian_side(side,final=descent_target,duration=descent_duration,start=start))
        return segments

    def lift_check(self,side,name,initial_z):
        self.pump(.04)
        if self.objects[name][2]<initial_z+.10:raise RuntimeError(side+' failed to physically lift '+name)
        self.event('lift_verified',side,name,z_m=self.objects[name][2])

    def left_feed(self,job):
        name,destination=job;self.synchronize_scene();pickup=np.array(self.objects[name][:3])
        self.pickup_target['left']=name
        segments=self.global_side('left',[pickup+[0,0,.15]],descent_target=pickup+[0,0,.003],descent_duration=4.)
        self.send_side('left','fetch_supply',segments)
        self.side_grip('left',0.);self.held['left']=name
        self.send_side('left','lift_supply',[self.cartesian_side('left',delta=[0,0,.20],duration=4.)])
        self.lift_check('left',name,pickup[2]);self.pickup_target['left']=None
        self.buffer.acquire('left');self.event('handoff_zone_acquired','left',name)
        self.synchronize_scene();offset=self.scene.tcp('left')[0]-np.asarray(self.objects[name][:3]);target=self.handoff+offset
        self.send_side('left','deliver_buffer',self.global_side('left',[target+[0,0,.10]],descent_target=target,descent_duration=3.))
        self.side_grip('left',.085);self.held['left']=None
        self.send_side('left','leave_buffer',[self.cartesian_side('left',delta=[0,0,.12],duration=3.)])
        self.send_side('left','clear_handoff_zone',self.global_side('left',[self.left_clear]))
        self.synchronize_scene();actual=np.asarray(self.objects[name][:3])
        if np.linalg.norm(actual[:2]-self.handoff[:2])>.008 or abs(actual[2]-self.handoff[2])>.004:
            raise RuntimeError('Physical handoff placement failed: '+name)
        self.buffer.placed(name);self.buffer.release('left')
        self.state('left','buffer_ready',name);self.event('handoff_released','left',name,measured_pose=self.objects[name])

    def right_entry(self,job):
        name,destination=job
        self.buffer.acquire('right');self.event('handoff_zone_acquired','right',name)
        self.synchronize_scene();pickup=np.asarray(self.objects[name][:3]);self.pickup_target['right']=name
        self.send_side('right','take_buffer',self.global_side('right',[pickup+[0,0,.15]],descent_target=pickup+[0,0,.003],descent_duration=4.))
        self.side_grip('right',0.);self.held['right']=name
        self.send_side('right','lift_buffer',[self.cartesian_side('right',delta=[0,0,.20],duration=4.)])
        self.lift_check('right',name,pickup[2]);self.buffer.picked(name);self.pickup_target['right']=None
        self.roles['left']='waiting_handoff_zone'
        self.synchronize_scene();offset=self.scene.tcp('right')[0]-np.asarray(self.objects[name][:3]);entry=destination+offset
        segments=self.global_side('right',[[.45,0,1.25],entry+[0,0,.06]],descent_target=entry,descent_duration=3.)
        self.send_side('right','position_installer',segments)
        self.buffer.release('right');self.roles['left']='ready_to_feed'
        self.event('handoff_zone_cleared','right',name)
        for attempt in range(2):
            self.synchronize_scene();pose=self.objects[name]
            tip=np.asarray(pose[:3])+rotation(pose[3:]).apply([0,0,-.045]);correction=np.r_[destination[:2]-tip[:2],0.]
            if np.linalg.norm(correction)<.0008:break
            self.send_side('right','center_tip',[self.cartesian_side('right',delta=correction,duration=.8)])
        self.side_thread('engage')

    def run_schedule(self):
        self.pickup_target={'left':None,'right':None}
        for name,destination in self.jobs:
            self.report['objects'][name]={'arm':'right','feeder':'left','installer':'right',
                'initial':self.objects[name][:3],'destination':destination.tolist(),'success':False}
        self.event('schedule_started')
        self.left_feed(self.jobs[0])
        for i,job in enumerate(self.jobs):
            self.pair_index=i+1;name,destination=job
            self.right_entry(job)
            thread=self.cartesian_side('right',delta=[0,0,-.020],duration=32.)
            self.installing=True
            self.send_side('right','screw_'+name,[thread],wait=False,start_spindle=True)
            self.event('installation_started','right',name)
            if i+1<len(self.jobs):self.left_feed(self.jobs[i+1])
            else:self.state('left','supply_complete')
            self.wait_side('right');self.pump(.15)
            self.verify_threads([('right',name,destination.tolist())]);self.side_thread('stop');self.installing=False
            self.side_grip('right',.085);self.held['right']=None
            self.send_side('right','installer_retreat',[self.cartesian_side('right',delta=[0,0,.10],duration=3.)])
            self.check_placement(name,destination);self.report['objects'][name]['success']=True
            self.report['assembly_cycles'].append({'job':i+1,'object':name,'feeder':'left','installer':'right'})
            self.event('installation_complete','right',name);self.save_report()
        self.roles={'left':'parking','right':'parking'}
        segments,elapsed=self.prepare_route([self.home_tcp_goals],{},carrying=False)
        self.execute_segments('final_park',segments,{},planning_seconds=elapsed)
        self.roles={'left':'complete','right':'complete'};self.event('schedule_complete')

    def finish_recording(self):
        if not self.report.get('success'):
            for motion in self.motions.values():
                if motion and motion.get('handle'):
                    try:self.wait_future(motion['handle'].cancel_goal_async(),3)
                    except Exception:pass
            self.pump(.1)
        super().finish_recording()


def main():
    rclpy.init();node=None;code=0
    try:node=CooperativeAssembly();node.start()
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

if __name__=='__main__':raise SystemExit(main())
