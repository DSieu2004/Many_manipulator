#!/usr/bin/env python3
"""Validate handoff identity/ownership and plot measured cooperative overlap."""
import argparse,json,sys,hashlib,shutil
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/dual_arm_mujoco/planner'))
from plot_control_signals import load_recording,plot_recording
from cooperative_state import HandoffBuffer

def evaluate(source,output):
    source=source.resolve();output.mkdir(parents=True,exist_ok=True)
    report=json.loads((source/'report.json').read_text())
    if not report['success']:raise ValueError('Task did not succeed')
    manifest,c,_=load_recording(source);events=report['cooperative_events'];buffer=HandoffBuffer()
    handed=[];received=[];installed=[];starts={};intervals=[]
    for e in events:
        kind,side,name=e['event'],e['arm'],e['object']
        if kind=='handoff_zone_acquired':buffer.acquire(side)
        elif kind=='handoff_released':buffer.placed(name);buffer.release('left');handed.append(name)
        elif kind=='lift_verified' and side=='right':buffer.picked(name);received.append(name)
        elif kind=='handoff_zone_cleared':buffer.release('right')
        elif kind=='installation_started':starts[name]=e['sim_time_s']
        elif kind=='installation_complete':installed.append(name);intervals.append((starts[name],e['sim_time_s'],name))
    expected=[t['object'] for t in report['tasks']]
    if handed!=expected or received!=expected or installed!=expected or buffer.owner or buffer.object:
        raise ValueError('Handoff transaction order/identity/final state mismatch')
    t=c['time_s'];dt=manifest['timestep_s']
    left_speed=np.sqrt(sum(c[f'left_j{j}_dq_rad_s']**2 for j in range(1,7)))
    spindle=c['aux_right_spindle_joint_velocity']
    overlap=(left_speed>.01)&(np.abs(spindle)>.05)&(c['left_motion_active']>.5)&(c['right_motion_active']>.5)
    errors=np.stack([c[f'{s}_j{j}_q_rad']-c[f'{s}_j{j}_q_ref_rad'] for s in ('left','right') for j in range(1,7)])
    metrics={'source_run':source.name,'success':True,'completed_jobs':len(installed),'handoff_identity_and_exclusion_verified':True,
        'rows':len(t),'sample_rate_hz':1/dt,'simulation_duration_s':float(t[-1]-t[0]),
        'feeder_moving_while_installer_spinning_s':float(overlap.sum()*dt),
        'overlap_thresholds':{'left_joint_speed_norm_rad_s':.01,'right_spindle_speed_rad_s':.05,'requires_both_arm_actions':True},
        'joint_rmse_rad':float(np.sqrt(np.mean(errors**2))),'joint_peak_error_rad':float(np.max(np.abs(errors))),
        'max_final_xy_error_m':max(o['xy_error_m'] for o in report['objects'].values()),
        'max_final_z_error_m':max(o['z_error_m'] for o in report['objects'].values())}
    live_path=source/'realtime_status.json'
    if live_path.exists():
        live=json.loads(live_path.read_text())
        metrics['live_updates_before_recording_closed']=live['updates_before_recording_closed']
        shutil.copy2(live_path,output/live_path.name)
    if len(expected)>1 and metrics['feeder_moving_while_installer_spinning_s']<1:
        raise ValueError('No meaningful measured cooperative overlap')
    plt.rcParams.update({'figure.facecolor':'white','axes.facecolor':'white','savefig.facecolor':'white','font.size':10})
    fig,ax=plt.subplots(4,1,figsize=(15,11),sharex=True)
    # Actual role intervals, with separate lanes, rather than mirrored task phases.
    role_events=[e for e in events if e['event'] not in ('handoff_zone_acquired','handoff_zone_cleared','thread_start','thread_stop','thread_engage','lift_verified','installation_started','installation_complete','handoff_released','schedule_started','schedule_complete')]
    for lane,side,color in ((1,'left','#1565c0'),(0,'right','#d32f2f')):
        es=[e for e in role_events if e['arm']==side]
        for k,e in enumerate(es):
            end=es[k+1]['sim_time_s'] if k+1<len(es) else t[-1]
            ax[0].broken_barh([(e['sim_time_s'],end-e['sim_time_s'])],(lane-.32,.64),facecolors=color,alpha=.25 if 'ready' in e['event'] else .8)
    ax[0].set_yticks([0,1],['Right: install','Left: feed']);ax[0].set_title('Different roles, same fasteners — measured cooperative execution')
    ax[1].plot(t,left_speed,color='#d32f2f',lw=.8,label='Actual feeder joint-speed norm');ax[1].set_ylabel('rad/s');ax[1].legend()
    ax[2].plot(t,c['aux_right_spindle_joint_reference']/(2*np.pi),'--',color='#1565c0',label='Setpoint')
    ax[2].plot(t,c['aux_right_spindle_joint_position']/(2*np.pi),color='#d32f2f',lw=.8,label='Actual installer spindle');ax[2].set_ylabel('Turns');ax[2].legend()
    ax[3].fill_between(t,overlap.astype(int),step='post',color='#2e7d32',alpha=.6,label=f'Feeding while screwing: {metrics["feeder_moving_while_installer_spinning_s"]:.3f} s')
    ax[3].set_ylabel('Overlap 0/1');ax[3].set_xlabel('Simulation time [s]');ax[3].legend()
    for a in ax:a.grid(alpha=.2)
    fig.tight_layout()
    for ext in ('png','pdf'):fig.savefig(output/f'cooperation_timeline.{ext}',dpi=150)
    plt.close(fig)
    if manifest.get('controller')=='smc':
        fig,axes=plt.subplots(6,2,figsize=(16,14),sharex=True)
        for col,side in enumerate(('left','right')):
            for j in range(1,7):
                a=axes[j-1,col]
                a.axhline(0,color='#1565c0',linestyle='--',lw=.8,label='Target s = 0')
                a.plot(t,c[f'{side}_j{j}_smc_s_rad_s'],color='#d32f2f',lw=.7,label='Actual s')
                a.set_ylabel(f'{side} J{j} s [rad/s]');a.grid(alpha=.2)
            axes[0,col].legend();axes[-1,col].set_xlabel('Simulation time [s]')
        fig.suptitle('SMC sliding surfaces over the cooperative task');fig.tight_layout()
        for ext in ('png','pdf'):fig.savefig(output/f'smc_surfaces.{ext}',dpi=150)
        plt.close(fig)
    plot_recording(source,output)
    (output/'validation.json').write_text(json.dumps(metrics,indent=2)+'\n')
    for name in ('report.json','recording.json','cooperation_events.jsonl'):
        shutil.copy2(source/name,output/name)
    checks={name:hashlib.sha256((source/name).read_bytes()).hexdigest() for name in ('control_signals.csv','raw_state.csv','cooperation_events.jsonl')}
    (output/'source_recording.json').write_text(json.dumps({'source':str(source),'sha256':checks},indent=2)+'\n')
    return metrics

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('source',type=Path);parser.add_argument('--output',type=Path,default=ROOT/'results/dual_arm/cooperative')
    args=parser.parse_args();print(json.dumps(evaluate(args.source,args.output),indent=2))
