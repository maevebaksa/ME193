"""Seeded random search, hill climbing, and cross-entropy search on identical budgets."""
from pathlib import Path
import csv
import json
import numpy as np
from .gaits import make_gait
from .runner import run_trial

PARAMETERS=('frequency_hz','hip_amplitude','knee_amplitude','hip_offset','knee_offset','knee_phase')
LOW=np.array([.5,.05,.05,-.6,.5,-3.14]);HIGH=np.array([2.,.5,.5,-.15,1.1,3.14])

def optimize(method='random',iterations=30,seed=0,model_path='models/robot.xml',duration=6.,
             energy_weight=0.,impact_weight=0.,environment='flat',disabled_motor=None,
             gait_factory=None,parameter_bounds=None,trial_options=None,
             speed_metric='speed_m_s',invalid_candidates='raise',
             heading_weight=0.,lateral_velocity_weight=0.):
    if method not in ('random','hillclimb','cem'):raise ValueError('Unknown optimization method')
    if iterations<1:raise ValueError('iterations must be positive')
    if invalid_candidates not in ('raise','record'):raise ValueError('Unknown invalid candidate policy')
    rng=np.random.default_rng(seed);best=None;history=[];best_score=-float('inf');best_speed=-float('inf')
    names,low,high=(PARAMETERS,LOW,HIGH) if parameter_bounds is None else parameter_bounds
    low=np.asarray(low,dtype=float);high=np.asarray(high,dtype=float)
    factory=gait_factory or make_gait
    center=(low+high)/2;spread=(high-low)*.25;population=[]
    for i in range(iterations):
        if method=='random':x=rng.uniform(low,high)
        elif method=='hillclimb':x=center if i==0 else np.clip(center+rng.normal(0,spread),low,high)
        else:x=np.clip(rng.normal(center,spread),low,high)
        parameters=dict(zip(names,map(float,x)))
        try:
            gait=factory(parameters)
            metrics=run_trial(gait,model_path,duration=duration,environment=environment,disabled_motor=disabled_motor,**(trial_options or {}))
        except ValueError as error:
            if invalid_candidates=='raise':raise
            history.append(dict(iteration=i+1,parameters=parameters,invalid=True,error=str(error),
                score=None,best_score=None if best is None else float(best_score),speed_m_s=None,
                speed_metric=speed_metric,best_speed_m_s=None if best_speed==-float('inf') else float(best_speed),fallen=None))
            continue
        measured_speed=metrics.get(speed_metric)
        if measured_speed is None or not np.isfinite(measured_speed):
            raise ValueError(f'Trial does not provide finite {speed_metric}; increase duration to include complete cycles')
        score=measured_speed-energy_weight*metrics['absolute_mechanical_work_J']/metrics.get('measured_interval_s',duration)-impact_weight*metrics.get('peak_ground_contact_force_N',metrics['peak_joint_constraint_norm_Nm'])-(1. if metrics['fallen'] else 0.)-abs(metrics['lateral_displacement_m'])*.1
        score-=heading_weight*abs(np.deg2rad(metrics.get('final_heading_change_deg',0.)))
        score-=lateral_velocity_weight*abs(metrics['lateral_displacement_m'])/metrics.get('measured_interval_s',duration)
        population.append((score,x.copy()))
        if score>best_score:
            best_score=score;best=dict(gait=gait,metrics=metrics,parameters=dict(zip(names,map(float,x))),score=float(score))
            if method=='hillclimb':center=x.copy()
        if not metrics['fallen']:best_speed=max(best_speed,measured_speed)
        history.append(dict(iteration=i+1,score=float(score),best_score=float(best_score),speed_m_s=measured_speed,speed_metric=speed_metric,
                            best_speed_m_s=None if best_speed==-float('inf') else float(best_speed),fallen=metrics['fallen'],parameters=dict(zip(names,map(float,x)))))
        if method=='cem' and (i+1)%6==0:
            elite=np.array([v for _,v in sorted(population,key=lambda p:p[0],reverse=True)[:2]])
            center=elite.mean(axis=0);spread=np.maximum(elite.std(axis=0),(high-low)*.05);population=[]
    return dict(method=method,seed=seed,iterations=iterations,best=best,history=history,
                objective=dict(speed_metric=speed_metric,energy_weight=energy_weight,impact_weight=impact_weight,
                    heading_weight_per_radian=heading_weight,lateral_velocity_weight=lateral_velocity_weight,
                    fall_penalty=1.,lateral_penalty=.1))

def run_study(out='artifacts/optimization',iterations=18,seeds=(0,1,2),**kwargs):
    out=Path(out);out.mkdir(parents=True,exist_ok=True);results=[]
    for method in ('random','hillclimb','cem'):
        for seed in seeds:
            print(f'{method}, seed {seed}, {iterations} trials',flush=True)
            result=optimize(method,iterations,seed,**kwargs);results.append(result)
            (out/f'{method}_{seed}.json').write_text(json.dumps(result,indent=2)+'\n')
    winner=max(results,key=lambda r:r['best']['score'])
    gait=winner['best']['gait'];provisional=gait['model_id']=='me193-provisional-v1'
    gait['id']='optimized-provisional' if provisional else 'optimized-cad';gait['name']='Optimized provisional gait' if provisional else 'Optimized CAD gait'
    # A data artifact, deliberately not executable code and never hardware approved.
    (out/'best_gait.json').write_text(json.dumps(gait,indent=2)+'\n')
    report=dict(provisional=provisional,hardware_validated=False,model_id=gait['model_id'],iterations_per_run=iterations,seeds=list(seeds),
                winner_method=winner['method'],winner_seed=winner['seed'],winner=winner['best'],
                selection_note='Best penalized training score; see separate long verification trial. Not validated on hardware.')
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    plot_study(results,out,iterations)
    return report

def plot_study(results,out,iterations):
    out=Path(out)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(15,4),sharey=True)
    for ax,method in zip(axes,('random','hillclimb','cem')):
        data=np.array([[np.nan if h['best_speed_m_s'] is None else h['best_speed_m_s']*100 for h in r['history']] for r in results if r['method']==method])
        x=np.arange(1,iterations+1)
        # A changing seed count can make a monotonic best-so-far mean decline.
        # Show the aggregate only once ALL seeds have an upright candidate.
        mean=np.mean(data,axis=0);std=np.std(data,axis=0)
        ax.plot(x,mean);ax.fill_between(x,mean-std,mean+std,alpha=.2);ax.set(title=method,xlabel='Evaluation');ax.grid(alpha=.2)
    metrics={r.get('objective',{}).get('speed_metric','speed_m_s') for r in results}
    label='Complete-cycle body speed' if metrics=={'phase_aligned_base_speed_m_s'} else ('Complete-cycle centroid speed' if metrics=={'phase_aligned_speed_m_s'} else 'Forward centroid speed')
    axes[0].set_ylabel('Best upright '+label.lower()+' (cm/s)\nMean ± SD across seeds');fig.tight_layout();fig.savefig(out/'learning_curves.png',dpi=170);plt.close(fig)
