#!/usr/bin/env python3
"""Prepare publication figures and tables from a pinned, successful ROS recording."""
import argparse,csv,hashlib,json,os,sys
from pathlib import Path
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/dual_arm_mujoco/planner'))
from plot_control_signals import load_recording

PAPER=ROOT/'papers/dual_arm_assembly';FIG=PAPER/'figures'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'figure.facecolor':'white',
 'axes.facecolor':'white','savefig.facecolor':'white','axes.spines.top':False,'axes.spines.right':False,
 'pdf.fonttype':42,'path.simplify':True,'path.simplify_threshold':.1})
BLUE='#1565c0';RED='#c62828'
def save(fig,name):
    fig.tight_layout()
    fig.savefig(FIG/(name+'.pdf'),bbox_inches='tight')
    fig.savefig(FIG/(name+'.png'),dpi=180,bbox_inches='tight')
    plt.close(fig)
def draw(source):
    FIG.mkdir(parents=True,exist_ok=True)
    manifest,c,_=load_recording(source)
    report=json.loads((source/'report.json').read_text())
    assert report['success'] and report['mode']=='cooperative_feeder_installer'
    assert manifest['controller']=='smc' and manifest['timestep_s']==.002
    evidence=json.loads((PAPER/'evidence/validation.json').read_text())
    assert evidence['source_run']==source.name
    t=c['time_s'];N=len(t);joints=[]
    for side in ('left','right'):
        for j in range(1,7):
            p=f'{side}_j{j}_';e=c[p+'q_rad']-c[p+'q_ref_rad']
            # Internal SMC fields share the controller evaluation instant. The
            # recorder's finalization row can contain the next integrated pose.
            # Keep every pose sample in RMSE and audit that tiny time discrepancy.
            np.testing.assert_allclose(c[p+'smc_s_rad_s'],c[p+'smc_velocity_error_rad_s']+16*c[p+'smc_error_rad'],atol=1e-7)
            tau=sum(c[p+'smc_tau_'+part+'_Nm'] for part in ('equivalent','linear','switch'))
            np.testing.assert_allclose(tau,c[p+'smc_tau_requested_Nm'],atol=1e-5)
            np.testing.assert_allclose(c[p+'tau_cmd_Nm'],np.clip(tau,-(330,330,150,56,56,56)[j-1],(330,330,150,56,56,56)[j-1]),atol=1e-5)
            joints.append({'arm':side,'joint':j,'rmse_rad':float(np.sqrt(np.mean(e**2))),
             'peak_rad':float(np.max(abs(e))),'peak_torque_Nm':float(np.max(abs(c[p+'tau_cmd_Nm']))),
             'saturation_samples':int(np.sum(c[p+'smc_torque_saturated'])),
             'boundary_percent':float(np.mean(abs(c[p+'smc_s_rad_s'])<=.04)*100),
             'logged_error_vs_pose_max_rad':float(np.max(abs(c[p+'smc_error_rad']-e)))})
    # Detailed references and actual positions use original 500 Hz samples.
    fig,axes=plt.subplots(3,2,figsize=(7.1,5.3),sharex=True)
    for col,side in enumerate(('left','right')):
        p=side+'_j1_';q=side+'_j2_'
        for row,stem in enumerate((p,q)):
            axes[row,col].plot(t,c[stem+'q_ref_rad'],'--',color=BLUE,lw=1,label='Setpoint')
            axes[row,col].plot(t,c[stem+'q_rad'],color=RED,lw=.65,label='Actual')
            axes[row,col].set_ylabel(f'J{row+1} [rad]')
        rms=np.sqrt(np.mean(np.stack([(c[f'{side}_j{j}_q_rad']-c[f'{side}_j{j}_q_ref_rad'])**2 for j in range(1,7)]),axis=0))
        axes[2,col].plot(t,1000*rms,color=RED,lw=.65)
        axes[2,col].set_ylabel('RMS 6 joints [mrad]');axes[2,col].set_xlabel('Simulation time [s]')
        axes[0,col].set_title('Left / feeder' if col==0 else 'Right / installer');axes[0,col].legend(fontsize=7,ncol=2)
    for ax in axes.flat:ax.grid(alpha=.2)
    save(fig,'tracking_compact')
    fig,axes=plt.subplots(2,2,figsize=(7.1,4.3),sharex=True)
    for col,side in enumerate(('left','right')):
        p=side+'_j2_'
        axes[0,col].plot(t,c[p+'smc_tau_requested_Nm'],'--',color=BLUE,lw=1,label='Requested')
        axes[0,col].plot(t,c[p+'tau_cmd_Nm'],color=RED,lw=.7,label='Applied')
        axes[0,col].set_ylabel('J2 torque [Nm]');axes[0,col].set_title(side.capitalize());axes[0,col].legend(fontsize=7)
        axes[1,col].axhline(0,color=BLUE,ls='--',lw=.8,label='Target s=0')
        axes[1,col].plot(t,c[p+'smc_s_rad_s'],color=RED,lw=.7,label='Actual s')
        axes[1,col].set_ylabel('J2 s [rad/s]');axes[1,col].set_xlabel('Simulation time [s]');axes[1,col].legend(fontsize=7)
    for ax in axes.flat:ax.grid(alpha=.2)
    save(fig,'torque_surface_compact')
    # Role/event timeline with explicit state labels; pale sections are waiting.
    ev=report['cooperative_events'];fig,axes=plt.subplots(3,1,figsize=(7.1,5.0),sharex=True,gridspec_kw={'height_ratios':[1.1,1,1]})
    left_starts=[e for e in ev if e['event']=='fetch_supply'];left_ends=[e for e in ev if e['event']=='buffer_ready']
    right_starts=[e for e in ev if e['event']=='installation_started'];right_ends=[e for e in ev if e['event']=='thread_stop']
    for lane,starts,ends,color,label in ((1,left_starts,left_ends,BLUE,'Feed'),(0,right_starts,right_ends,RED,'Screw')):
        for i,(a,b) in enumerate(zip(starts,ends),1):
            start,end=a['sim_time_s'],b['sim_time_s']
            axes[0].broken_barh([(start,end-start)],(lane-.32,.64),facecolors=color,alpha=.85)
            axes[0].text((start+end)/2,lane,f'{i}',color='white',ha='center',va='center',fontsize=8)
    axes[0].set_yticks([0,1],['Right: screw','Left: feed']);axes[0].set_ylim(-.6,1.6)
    speed=np.sqrt(sum(c[f'left_j{j}_dq_rad_s']**2 for j in range(1,7)))
    overlap=(speed>.01)&(abs(c['aux_right_spindle_joint_velocity'])>.05)&(c['left_motion_active']>.5)&(c['right_motion_active']>.5)
    axes[1].plot(t,c['aux_right_spindle_joint_reference']/(2*np.pi),'--',color=BLUE,lw=1,label='Setpoint')
    axes[1].plot(t,c['aux_right_spindle_joint_position']/(2*np.pi),color=RED,lw=.7,label='Actual')
    axes[1].set_ylabel('Spindle [turns]');axes[1].legend(fontsize=7,ncol=2)
    axes[2].fill_between(t,overlap.astype(int),step='post',color='#2e7d32',alpha=.75)
    axes[2].set_ylabel('Measured overlap');axes[2].set_yticks([0,1]);axes[2].set_xlabel('Simulation time [s]')
    for ax in axes:ax.grid(alpha=.2)
    save(fig,'cooperation_compact')
    fig,axes=plt.subplots(2,1,figsize=(7.1,4.5),sharex=True)
    for i,name in enumerate(report['objects']):
        axes[0].plot(t,1000*c[f'aux_{name}_depth_position'],color=RED,ls=('-', '--', ':','-.',(0,(5,1)),(0,(1,2)))[i],lw=.9,label=f'Bolt {i+1}')
        axes[1].plot(t,1000*(c[f'aux_{name}_depth_position']-.004*c[f'aux_{name}_rotation_position']/(2*np.pi)),color=RED,lw=.6)
    axes[0].axhline(20,color=BLUE,ls='--',lw=1,label='Target 20 mm');axes[0].set_ylabel('Insertion [mm]');axes[0].legend(fontsize=7,ncol=4)
    axes[1].axhline(0,color=BLUE,ls='--',lw=.9);axes[1].set_ylabel('Helix residual [mm]');axes[1].set_xlabel('Simulation time [s]')
    for ax in axes:ax.grid(alpha=.2)
    save(fig,'insertion_compact')
    table=[]
    for i,(name,obj) in enumerate(report['objects'].items(),1):
        table.append(f"{i} & {obj['turns']:.5f} & {1000*obj['thread']['depth_m']:.4f} & {1000*obj['xy_error_m']:.3f} & {1000*obj['z_error_m']:.3f} \\\\")
    (PAPER/'bolt_rows.tex').write_text('\\newcommand{\\BoltRows}{%\n'+'\n'.join(table)+'\n}\n')
    table=[f"{'Trái' if a['arm']=='left' else 'Phải'} & J{a['joint']} & {1000*a['rmse_rad']:.4f} & {1000*a['peak_rad']:.4f} & {a['peak_torque_Nm']:.2f} \\\\" for a in joints]
    (PAPER/'joint_rows.tex').write_text('\\newcommand{\\JointRows}{%\n'+'\n'.join(table)+'\n}\n')
    summary={'source_run':source.name,'source_directory':str(source),'samples':N,'joints':joints,
     'main_metrics':evidence,'thread_limitations':'analytic helical equality; not resolved thread flank contacts',
     'torque_saturated_samples_total':sum(j['saturation_samples'] for j in joints),
     'minimum_within_boundary_percent':min(j['boundary_percent'] for j in joints),
     'task_interval_s':ev[-1]['sim_time_s']-ev[0]['sim_time_s']}
    macros={'RunID':r'\detokenize{'+source.name+'}','Duration':f"{t[-1]-t[0]:.3f}",
     'SampleCount':f'{N:,}'.replace(',',r'\,'),'Overlap':f'{overlap.sum()*.002:.3f}',
     'JointRMSE':f"{evidence['joint_rmse_rad']:.6e}",'RMSEDeg':f"{np.rad2deg(evidence['joint_rmse_rad']):.5f}",
     'JointPeak':f"{evidence['joint_peak_error_rad']:.6e}",'XYMax':f"{1000*evidence['max_final_xy_error_m']:.3f}",
     'ZMax':f"{1000*evidence['max_final_z_error_m']:.3f}",'LiveUpdates':str(evidence['live_updates_before_recording_closed'])}
    (PAPER/'metrics.tex').write_text('\n'.join('\\newcommand{\\'+k+'}{'+v+'}' for k,v in macros.items())+'\n')
    # Restore one original recorded state for an illustrative MuJoCo render.
    import mujoco as mj
    index=int(np.flatnonzero(overlap)[min(1500,int(overlap.sum())-1)])
    with (source/'raw_state.csv').open() as stream:
        reader=csv.reader(stream);names=next(reader)
        for i,row in enumerate(reader):
            if i==index:break
    m=mj.MjModel.from_xml_path(str(ROOT/'install/dual_arm_mujoco/share/dual_arm_mujoco/models/cooperative_scene.xml'))
    d=mj.MjData(m);d.qpos[:]=[float(row[names.index(f'qpos_{i}')]) for i in range(m.nq)]
    d.qvel[:]=[float(row[names.index(f'qvel_{i}')]) for i in range(m.nv)]
    for name in report['objects']:d.eq_active[m.equality(name+'_engage').id]=int(c[name+'_engage_active'][index])
    mj.mj_forward(m,d);m.vis.global_.offwidth=1800;m.vis.global_.offheight=1100
    renderer=mj.Renderer(m,height=1100,width=1800)
    camera=mj.MjvCamera();mj.mjv_defaultCamera(camera);camera.lookat[:]=[0,.20,1.02]
    camera.distance=2.8;camera.azimuth=95;camera.elevation=-45
    renderer.update_scene(d,camera=camera)
    plt.imsave(FIG/'scene_recorded.png',renderer.render());renderer.close()
    summary['scene_frame_time_s']=float(t[index]);summary['scene_frame_source']='original raw_state.csv qpos/qvel, no new physics rollout'
    (PAPER/'analysis.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='joints'},indent=2))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('source',type=Path)
    draw(parser.parse_args().source.resolve())
