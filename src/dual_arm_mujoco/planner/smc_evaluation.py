"""Evaluate recorded torque SMC without synthesizing measurements."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from plot_control_signals import load_recording,save


def evaluate(directory,output,benchmark=None):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    meta,c,intervals=load_recording(directory)
    if meta.get('controller')!='smc':raise ValueError('Expected an SMC recording')
    gains=meta['smc'];t=c['time_s'];phi=gains['phi'];result={'controller':'boundary_layer_model_assisted_smc',
        'rows':len(t),'sampling_hz':1/meta['timestep_s'],'gains':gains,'joints':{},
        'reference_interpolator':meta.get('reference_interpolator'),'missing_samples':0}
    plt.rcParams.update({'figure.facecolor':'white','axes.facecolor':'white','font.size':9})
    fig,axes=plt.subplots(6,2,figsize=(16,16),sharex=True)
    for col,side in enumerate(('left','right')):
        active=c[side+'_motion_active']>.5
        for j in range(1,7):
            key=f'{side}_j{j}_';e=c[key+'q_rad']-c[key+'q_ref_rad'];s=c[key+'smc_s_rad_s']
            np.testing.assert_allclose(s,c[key+'smc_velocity_error_rad_s']+gains['lambda']*e,atol=1e-7)
            total=sum(c[key+'smc_tau_'+field+'_Nm'] for field in ('equivalent','linear','switch'))
            np.testing.assert_allclose(total,c[key+'smc_tau_requested_Nm'],atol=1e-5)
            limit=(330,330,150,56,56,56)[j-1]
            np.testing.assert_allclose(np.clip(total,-limit,limit),c[key+'tau_cmd_Nm'],atol=1e-5)
            result['joints'][side+'_j'+str(j)]={'rmse_rad':float(np.sqrt(np.mean(e**2))),
                'motion_rmse_rad':float(np.sqrt(np.mean(e[active]**2))) if np.any(active) else None,
                'max_abs_error_rad':float(np.max(abs(e))),'max_abs_s_rad_s':float(np.max(abs(s))),
                'within_boundary_percent':float(np.mean(abs(s)<=phi)*100),
                'torque_saturation_percent':float(np.mean(c[key+'smc_torque_saturated'])*100),
                'max_abs_torque_Nm':float(np.max(abs(c[key+'tau_cmd_Nm'])))}
            ax=axes[j-1,col];ax.axhline(0,color='#1565c0',linestyle='--',label='s target = 0')
            ax.axhline(phi,color='grey',linestyle=':');ax.axhline(-phi,color='grey',linestyle=':')
            ax.plot(t,s,color='#d32f2f',linewidth=.8,label='Measured s');ax.set_ylabel(f'{side} J{j}: s [rad/s]');ax.grid(alpha=.2)
    for ax in axes[-1]:ax.set_xlabel('Simulation time [s]')
    axes[0,0].legend();fig.suptitle('SMC sliding surfaces — dashed grey bounds ±phi; full 500 Hz recording')
    fig.tight_layout(rect=(0,0,1,.97));save(fig,output,'smc_sliding_surfaces')
    fig,axes=plt.subplots(6,2,figsize=(16,16),sharex=True)
    for col,side in enumerate(('left','right')):
        for j in range(1,7):
            key=f'{side}_j{j}_';ax=axes[j-1,col]
            ax.plot(t,c[key+'smc_tau_requested_Nm'],color='#1565c0',linestyle='--',label='Requested torque')
            ax.plot(t,c[key+'tau_cmd_Nm'],color='#d32f2f',linewidth=.8,label='Applied torque')
            ax.plot(t,c[key+'smc_tau_equivalent_Nm'],color='grey',linewidth=.6,label='Model/equivalent')
            ax.plot(t,c[key+'smc_tau_switch_Nm'],color='#2e7d32',linewidth=.6,label='Switching component')
            ax.plot(t,c[key+'smc_tau_linear_Nm'],color='#8e24aa',linewidth=.6,label='Linear reaching')
            ax.set_ylabel(f'{side} J{j}: torque [Nm]');ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=7);fig.suptitle('SMC torque decomposition — direct torque actuation, no hidden PD')
    for ax in axes[-1]:ax.set_xlabel('Simulation time [s]')
    fig.tight_layout(rect=(0,0,1,.97));save(fig,output,'smc_torque_components')
    if benchmark:
        benchmark=Path(benchmark);data={mode:np.genfromtxt(benchmark/(mode+'_tracking.csv'),delimiter=',',names=True) for mode in ('pd','smc')}
        np.testing.assert_array_equal(data['pd']['time_s'],data['smc']['time_s'])
        bench={'duration_s':10,'sampling_hz':500,'initial_error_rad':.02,'disturbance_Nm':2.,
            'disturbance_interval_s':[2.5,3.5],
            'baseline':'native implicit PD Kp=5000 Kv=500 plus bias; total torque capped',
            'note':'Same analytic sin^3 reference, initial state, actuator limits and disturbance; one simulated scenario.',
            'metrics':{}}
        fig,axes=plt.subplots(6,2,figsize=(16,16),sharex=True)
        for mode,a in data.items():
            errors=[]
            for i in range(1,13):
                np.testing.assert_array_equal(a[f'j{i}_q_ref'],data['pd'][f'j{i}_q_ref'])
                np.testing.assert_equal(a[f'j{i}_q'][0],data['pd'][f'j{i}_q'][0])
                np.testing.assert_equal(a[f'j{i}_dq'][0],data['pd'][f'j{i}_dq'][0])
                assert np.max(abs(a[f'j{i}_tau'])) <= (330,330,150,56,56,56)[(i-1)%6]+1e-6
                errors.append(a[f'j{i}_q']-a[f'j{i}_q_ref'])
            errors=np.stack(errors,axis=1)
            bench['metrics'][mode]={'rmse_rad':float(np.sqrt(np.mean(errors**2))),
                'max_abs_error_rad':float(np.max(abs(errors))),
                'after_initial_transient_rmse_rad':float(np.sqrt(np.mean(errors[a['time_s']>=.5]**2)))}
            for i in range(12):
                ax=axes[i%6,i//6];ax.plot(a['time_s'],errors[:,i],label=mode.upper(),
                    color='#757575' if mode=='pd' else '#d32f2f',linestyle='--' if mode=='pd' else '-')
                ax.set_ylabel(('left' if i<6 else 'right')+f' J{i%6+1} error [rad]');ax.grid(alpha=.2)
        axes[0,0].legend()
        for ax in axes.flat:ax.axhline(0,color='#1565c0',linestyle=':',linewidth=.7)
        for ax in axes[-1]:ax.set_xlabel('Time [s]')
        fig.suptitle('Controlled benchmark — native PD baseline vs SMC, initial error + torque pulse')
        fig.tight_layout(rect=(0,0,1,.97));save(fig,output,'pd_vs_smc_tracking')
        (output/'benchmark_summary.json').write_text(json.dumps(bench,indent=2)+'\n')
        result['benchmark']=bench
    result['aggregate_rmse_rad']=float(np.sqrt(np.mean([v['rmse_rad']**2 for v in result['joints'].values()])))
    (output/'smc_metrics.json').write_text(json.dumps(result,indent=2)+'\n')
    return result

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--benchmark',type=Path)
    args=parser.parse_args();metrics=evaluate(args.directory,args.output,args.benchmark)
    print(json.dumps({'rmse_rad':metrics['aggregate_rmse_rad'],'rows':metrics['rows']},indent=2))
