#!/usr/bin/env python3
"""A4-sized control plots, avoiding unreadably downscaled dashboard exports."""
from pathlib import Path
import argparse,sys,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[2]
sys_path=str(ROOT/'src/dual_arm_mujoco/planner')
sys.path.insert(0,sys_path)
from plot_control_signals import load_recording

def prepare(source):
    meta,c,_=load_recording(source)
    evidence=json.loads((ROOT/'papers/dual_arm_assembly/evidence/validation.json').read_text())
    if source.resolve().name!=evidence['source_run']:raise ValueError('Source run mismatch')
    out=ROOT/'papers/dual_arm_assembly/figures';t=c['time_s']
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8.2,'figure.facecolor':'white','axes.facecolor':'white',
        'axes.spines.right':False,'axes.spines.top':False,'pdf.fonttype':42,'savefig.facecolor':'white'})
    for side in ('left','right'):
        fig,axes=plt.subplots(6,2,figsize=(7,7.3),sharex=True)
        for j in range(1,7):
            p=f'{side}_j{j}_';a,b=axes[j-1]
            a.plot(t,c[p+'q_ref_rad'],'--',color='#1565c0',lw=.85,label='Setpoint')
            a.plot(t,c[p+'q_rad'],color='#c62828',lw=.6,label='Actual')
            a.set_ylabel(f'J{j} [rad]');a.ticklabel_format(axis='y',useOffset=False)
            low=min(c[p+'q_ref_rad'].min(),c[p+'q_rad'].min());high=max(c[p+'q_ref_rad'].max(),c[p+'q_rad'].max())
            if high-low<.1:a.set_ylim((low+high)/2-.05,(low+high)/2+.05)
            b.plot(t,c[p+'smc_tau_requested_Nm'],'--',color='#1565c0',lw=.85,label='Requested')
            b.plot(t,c[p+'tau_cmd_Nm'],color='#c62828',lw=.6,label='Applied')
            b.set_ylabel(f'J{j} [Nm]')
        for a in axes.flat:a.grid(alpha=.2)
        axes[0,0].legend(fontsize=7,ncol=2);axes[0,1].legend(fontsize=7,ncol=2)
        for a in axes[-1]:a.set_xlabel('Simulation time [s]')
        fig.tight_layout(h_pad=.65,w_pad=.8)
        fig.savefig(out/f'appendix_{side}_control.pdf',bbox_inches='tight');plt.close(fig)
    fig,axes=plt.subplots(6,2,figsize=(7,7.3),sharex=True)
    for col,side in enumerate(('left','right')):
        for j in range(1,7):
            a=axes[j-1,col];p=f'{side}_j{j}_'
            a.axhline(0,ls='--',color='#1565c0',lw=.8,label='Target s=0')
            a.plot(t,c[p+'smc_s_rad_s'],color='#c62828',lw=.65,label='Actual s')
            a.set_ylabel(f'J{j} [rad/s]');a.grid(alpha=.2)
        axes[0,col].set_title(side.capitalize());axes[0,col].legend(fontsize=7,ncol=2)
    for a in axes[-1]:a.set_xlabel('Simulation time [s]')
    fig.tight_layout(h_pad=.65,w_pad=.8);fig.savefig(out/'appendix_smc.pdf',bbox_inches='tight');plt.close(fig)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('source',type=Path);prepare(parser.parse_args().source)
