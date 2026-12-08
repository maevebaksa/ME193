"""Read-only runner instrumentation: commanded stroke, tracking, contact slip and speed."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):os.environ[key]='1'
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
import mujoco
from me193.shared import sample_gait
from me193.cad.kinematics import fk
from me193.sim.runner import run_trial
from me193.sim.model import JOINTS
OUT=ROOT/'artifacts/cad_speed_diagnosis/kinematic_slip'
LEGS=('fl','fr','rl','rr')
CASES=[('fast_crawl','artifacts/cad_lift_search/crawl_comparison/extended_cap_3_60s','models/cad_bracket/robot.xml'),
       ('gentle_lift','artifacts/cad_lift_search/weight_transfer/candidate_0_60s','models/cad_bracket/robot.xml'),
       ('large_step_short','artifacts/cad_speed_diagnosis/actuator_sensitivity/trials/large_fast_lift_nominal','artifacts/cad_speed_diagnosis/actuator_sensitivity/models/nominal/robot.xml')]


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def lag_estimate(command,actual,dt=.01):
    if np.std(command)<1e-8 or np.std(actual)<1e-8:return None
    candidates=[]
    for offset in range(-50,51):
        if offset>0:a,b=command[:-offset],actual[offset:]
        elif offset<0:a,b=command[-offset:],actual[:offset]
        else:a,b=command,actual
        correlation=float(np.corrcoef(a,b)[0,1])
        if math.isfinite(correlation):candidates.append((correlation,-abs(offset),offset))
    best=max(candidates)
    return dict(lag_s=best[2]*dt,correlation=best[0],interpretation='Best waveform correlation within plus/minus0.5s; positive means actual follows command, not an isolated servo delay.')


def diagnose(label,source_dir,model_path):
    source_dir=ROOT/source_dir;model_path=ROOT/model_path;out=OUT/label;out.mkdir(parents=True,exist_ok=True)
    gait=json.loads((source_dir/'gait.json').read_text());reference=json.loads((source_dir/'metrics.json').read_text())
    profile=json.loads((model_path.parent/'profile.json').read_text());settle=reference['settle_s'];frequency=gait['frequency_hz'];period=1/frequency
    meta=gait['metadata'];duty=meta['duty_factor'];offsets=meta['leg_phase_cycles']
    source_files=[Path(__file__),ROOT/'me193/sim/runner.py',ROOT/'me193/sim/clearance.py',ROOT/'me193/shared.py',ROOT/'me193/cad/kinematics.py',model_path,model_path.parent/'profile.json',source_dir/'gait.json',source_dir/'metrics.json']
    sources={str(p.relative_to(ROOT)):sha(p) for p in source_files}
    for p in source_files:
        target=out/'sources'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,target)
    state=dict(count=0,rows=[],feet={leg:[] for leg in LEGS},next_log=settle,last_step=-1.,max_fk_error_m=0.,
        sums={key:np.zeros(len(JOINTS)) for key in ('raw_error_sq','limited_error_sq','near_bound','demand_clipped','braking_clipped','slew_limited','abs_power')})
    cached={};original_forward=mujoco.mj_forward
    def observe(model,data):
        t=float(data.time)
        if t<settle or t<=state['last_step']:return
        state['last_step']=t
        if not cached:
            cached['base']=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base')
            cached['jids']=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n) for n in JOINTS]
            cached['qids']=[int(model.jnt_qposadr[j]) for j in cached['jids']]
            cached['aids']=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,n) for n in JOINTS]
            cached['ground']=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'ground')
            cached['foot_geoms']={mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,profile['foot_geoms'][leg]):leg for leg in LEGS}
            cached['sites']={leg:mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_SITE,profile['foot_sites'][leg]) for leg in LEGS}
            cached['jacp']=np.zeros((3,model.nv));cached['jacr']=np.zeros((3,model.nv))
        aids=cached['aids'];rawdict=sample_gait(gait,max(0,t-float(model.opt.timestep)-settle))
        raw=np.array([rawdict[n] for n in JOINTS]);limited=np.array(data.ctrl[aids]);actual=np.array(data.qpos[cached['qids']])
        velocity=np.array(data.actuator_velocity[aids]);force=np.array(data.actuator_force[aids]);bounds=np.max(np.abs(model.actuator_forcerange[aids]),axis=1)
        demand=model.actuator_gainprm[aids,0]*limited+model.actuator_biasprm[aids,0]+model.actuator_biasprm[aids,1]*data.actuator_length[aids]+model.actuator_biasprm[aids,2]*velocity
        clipped=np.abs(demand)>bounds+1e-7;state['count']+=1
        values=dict(raw_error_sq=(raw-actual)**2,limited_error_sq=(limited-actual)**2,
            near_bound=(bounds>1e-8)&(np.abs(force)>=.98*bounds),demand_clipped=clipped,
            braking_clipped=clipped&(demand*velocity<0),slew_limited=np.abs(raw-limited)>1e-5,abs_power=np.abs(force*velocity))
        for key,value in values.items():state['sums'][key]+=value
        if t+1e-10<state['next_log']:return
        state['next_log']+=.01
        state['rows'].append([t,*raw,*limited,*actual,*velocity,*force,*bounds,*demand])
        base=cached['base'];rotation=data.xmat[base].reshape(3,3);origin=data.xpos[base]
        normal=data.geom_xmat[cached['ground']].reshape(3,3)[:,2]
        contacts={leg:dict(force=0.,weighted_speed=0.,weighted_v=np.zeros(3)) for leg in LEGS}
        for ci in range(data.ncon):
            contact=data.contact[ci];pair=(int(contact.geom1),int(contact.geom2))
            if cached['ground'] not in pair:continue
            geom=pair[1] if pair[0]==cached['ground'] else pair[0]
            if geom not in cached['foot_geoms']:continue
            leg=cached['foot_geoms'][geom];wrench=np.zeros(6);mujoco.mj_contactForce(model,data,ci,wrench);load=max(0.,float(wrench[0]))
            mujoco.mj_jac(model,data,cached['jacp'],cached['jacr'],np.array(contact.pos),int(model.geom_bodyid[geom]))
            v=cached['jacp']@data.qvel;v-=normal*np.dot(v,normal)
            contacts[leg]['force']+=load;contacts[leg]['weighted_speed']+=load*float(np.linalg.norm(v));contacts[leg]['weighted_v']+=load*v
        actualdict=dict(zip(JOINTS,actual));limiteddict=dict(zip(JOINTS,limited))
        for leg in LEGS:
            cmd=fk(profile,leg,rawdict[leg+'_hip'],rawdict[leg+'_knee']);ctrl=fk(profile,leg,limiteddict[leg+'_hip'],limiteddict[leg+'_knee'])
            measured=fk(profile,leg,actualdict[leg+'_hip'],actualdict[leg+'_knee']);world=origin+rotation@measured
            state['max_fk_error_m']=max(state['max_fk_error_m'],float(np.linalg.norm(world-data.site_xpos[cached['sites'][leg]])))
            c=contacts[leg];loaded=c['force']>=.1;speed=c['weighted_speed']/c['force'] if loaded else 0.;v=c['weighted_v']/c['force'] if loaded else np.zeros(3)
            stance=((max(0,t-settle)*frequency+offsets[leg])%1)<duty
            state['feet'][leg].append([t,*cmd,*ctrl,*measured,*world,c['force'],speed,*v,int(loaded),int(stance)])
    def wrapped_forward(model,data):
        original_forward(model,data);observe(model,data)
    try:
        mujoco.mj_forward=wrapped_forward
        metrics=run_trial(gait,model_path,duration=reference['duration_s'],settle=settle,record_dir=out/'replay',video=False,
            pad_friction=reference.get('pad_friction'),paddle_slew_rad_s=reference['paddle_slew_rad_s'],initial_sole_clearance_m=reference.get('initial_sole_clearance_m'))
    finally:mujoco.mj_forward=original_forward
    keys=('speed_m_s','forward_displacement_m','lateral_displacement_m','final_heading_change_deg','absolute_mechanical_work_J')
    differences={key:metrics[key]-reference[key] for key in keys};reproduced=all(abs(value)<1e-8 for value in differences.values())
    if any(sha(ROOT/name)!=digest for name,digest in sources.items()):raise RuntimeError('Source changed during diagnostic replay')
    joint_data=np.array(state['rows']);count=state['count'];joint_summary={}
    for i,name in enumerate(JOINTS):
        joint_summary[name]=dict(rms_raw_tracking_error_rad=math.sqrt(state['sums']['raw_error_sq'][i]/count),
            rms_limited_tracking_error_rad=math.sqrt(state['sums']['limited_error_sq'][i]/count),
            near_available_torque_bound_fraction=float(state['sums']['near_bound'][i]/count),
            nominal_PD_demand_clipped_fraction=float(state['sums']['demand_clipped'][i]/count),
            nominal_braking_demand_clipped_fraction=float(state['sums']['braking_clipped'][i]/count),
            target_slew_limited_fraction=float(state['sums']['slew_limited'][i]/count),
            mean_absolute_mechanical_power_W=float(state['sums']['abs_power'][i]/count),
            waveform_lag=lag_estimate(joint_data[:,1+len(JOINTS)+i],joint_data[:,1+2*len(JOINTS)+i]))
    with (out/'joint_tracking.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['time_s']+[name+'_'+field for field in ('raw_target_rad','limited_target_rad','actual_rad','velocity_rad_s','force_Nm','available_bound_Nm','nominal_PD_demand_Nm') for name in JOINTS]);writer.writerows(state['rows'])
    feet={}
    for leg,rows in state['feet'].items():
        data=np.array(rows);times=data[:,0];load=data[:,18];speed=data[:,14]
        # Column indices: time; raw3; limited3; actual-body3; actual-world3; force; slip-speed; slip-velocity3; loaded; planned-stance.
        def at(phase):
            q=sample_gait(gait,(phase%1)*period);return fk(profile,leg,q[leg+'_hip'],q[leg+'_knee'])
        start=(-offsets[leg])%1;end=start+duty;command_delta=float(at(end)[0]-at(start)[0])
        sampled=np.array([at(phase) for phase in np.linspace(0,1,601,endpoint=False)])
        body_stance=[];world_stance=[]
        for cycle in range(-1,int(reference['duration_s']*frequency)+1):
            begin=settle+(cycle-offsets[leg])*period;finish=begin+duty*period
            if begin<times[0] or finish>times[-1]:continue
            body_stance.append(float(np.interp(finish,times,data[:,7])-np.interp(begin,times,data[:,7])))
            world_stance.append(float(np.interp(finish,times,data[:,10])-np.interp(begin,times,data[:,10])))
        feet[leg]=dict(commanded_body_pin_x_span_m=float(np.ptp(sampled[:,0])),commanded_stance_pin_dx_m=command_delta,
            command_endpoint_no_slip_speed_m_s=-command_delta*frequency/duty,
            mean_actual_body_pin_stance_dx_m=float(np.mean(body_stance)) if body_stance else None,
            mean_world_pin_stance_dx_m=float(np.mean(world_stance)) if world_stance else None,
            loaded_contact_slip_distance_m=float(np.trapezoid(speed,times)),loaded_sample_time_s=float(np.trapezoid(load,times)),
            mean_loaded_contact_slip_speed_m_s=float(speed.sum()/max(1,load.sum())),
            signed_contact_slip_x_m=float(np.trapezoid(data[:,15],times)),
            rms_pin_tracking_error_mm=float(1000*np.sqrt(np.mean(np.sum((data[:,1:4]-data[:,7:10])**2,axis=1)))))
        with (out/f'{leg}_pin_contact.csv').open('w',newline='') as f:
            writer=csv.writer(f);writer.writerow(['time_s']+[prefix+axis+'_m' for prefix in ('command_body_pin_','limited_body_pin_','actual_body_pin_','actual_world_pin_') for axis in ('x','y','z')]+['normal_force_N','loaded_contact_slip_speed_m_s','loaded_slip_vx_m_s','loaded_slip_vy_m_s','loaded_slip_vz_m_s','loaded','planned_stance']);writer.writerows(rows)
    report=dict(label=label,source_trial=str(source_dir.relative_to(ROOT)),model_id=gait['model_id'],source_hashes=sources,
        replay_reproduced_reference=reproduced,replay_differences=differences,reference_metrics=reference,
        nominal_stroke_m=meta['stroke_m'],frequency_hz=frequency,duty_factor=duty,
        nominal_no_slip_stance_speed_m_s=meta['stroke_m']*frequency/duty,
        actual_com_speed_m_s=metrics['speed_m_s'],target_slew_rad_s=reference['paddle_slew_rad_s'],
        foot_kinematics=feet,joint_tracking=joint_summary,maximum_fk_vs_pin_site_error_m=state['max_fk_error_m'],
        notes=['Instrumentation observes the normal runner after its existing mj_forward call; no physics settings or forces changed.',
        'Nominal stroke*f/duty is a commanded no-slip stance-speed reference, not a universal hardware upper bound; leg scales and body weight shifts change actual per-leg pin motion.',
        'Contact slip is force-weighted mean magnitude of foot material velocity at actual ground contacts, computed by point Jacobians; integrated at100Hz. Pin travel alone is not slip.',
        'Torque clipping uses compiled affine actuator demand and the actual per-step force range. Symmetric braking limitations are described, not causally changed here.',
        'World FK pin trajectory is checked against the MuJoCo pin site. Large-step short trial is provisional; do not promote as long-verified performance.'])
    write(out/'diagnosis.json',report)
    print(label,'reproduced',reproduced,'actualcm',100*report['actual_com_speed_m_s'],'nominalcm',100*report['nominal_no_slip_stance_speed_m_s'],flush=True)
    if not reproduced:raise RuntimeError('Read-only replay did not reproduce reference; inspect differences before drawing conclusions')
    return report


def main():
    OUT.mkdir(parents=True,exist_ok=True);reports=[]
    for label,source,model in CASES:
        print('Diagnosing',label,flush=True);reports.append(diagnose(label,source,model))
    write(OUT/'summary.json',dict(cases=reports,published=False,classification='Read-only diagnostic replay/ablation, not an optimizer study'))
    render(reports)


def render(reports):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    labels=[r['label'] for r in reports];x=np.arange(len(labels))
    fig,axes=plt.subplots(1,2,figsize=(13,5))
    for shift,key,label,color in ((-.2,'nominal_no_slip_stance_speed_m_s','Nominal stroke*f/duty','#8f9bad'),(.2,'actual_com_speed_m_s','Actual COM speed','#218579')):
        values=[100*r[key] for r in reports];axes[0].bar(x+shift,values,.4,label=label,color=color)
        for xx,value in zip(x+shift,values):axes[0].text(xx,value+.1,f'{value:.2f}',ha='center',fontsize=9)
    axes[0].set(xticks=x,xticklabels=labels,ylabel='cm/s',title='Commanded stance speed and actual forward progress');axes[0].legend(fontsize=9)
    for i,leg in enumerate(LEGS):axes[1].bar(x+(i-1.5)*.2,[100*r['foot_kinematics'][leg]['mean_loaded_contact_slip_speed_m_s'] for r in reports],.2,label=leg.upper())
    axes[1].set(xticks=x,xticklabels=labels,ylabel='Mean loaded contact slip(cm/s)',title='Ground-contact material slip, not pin displacement');axes[1].legend(ncol=4,fontsize=9)
    for ax in axes:ax.tick_params(axis='x',labelrotation=15);ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.suptitle('Diagnostic replays: unchanged6V physics; large-step case is short/provisional');fig.tight_layout();fig.savefig(OUT/'speed_and_slip.png',dpi=180);plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(13,10),sharex=True);names=JOINTS[:8];positions=np.arange(8)
    for i,r in enumerate(reports):
        for ax,key,scale in zip(axes,('rms_limited_tracking_error_rad','nominal_PD_demand_clipped_fraction','target_slew_limited_fraction'),(180/math.pi,100,100)):
            ax.bar(positions+(i-1)*.25,[r['joint_tracking'][name][key]*scale for name in names],.25,label=r['label'])
    for ax,title,ylabel in zip(axes,('Servo tracking error after target-rate limiter','Demand exceeding current torque-speed bound','Raw targets differing from rate-limited targets'),('RMS error(deg)','Physics steps(%)','Physics steps(%)')):
        ax.set(title=title,ylabel=ylabel);ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    axes[0].legend(ncol=3);axes[-1].set_xticks(positions,names,rotation=20);fig.tight_layout();fig.savefig(OUT/'tracking_and_limits.png',dpi=180);plt.close(fig)
    lines=['# Gait-speed diagnosis','', 'These are diagnostic replays/ablations, not optimization runs. Every replay must reproduce its source metrics before interpretation. No actuator, friction, control or mass assumption is changed by this script.','',
        '| Case | Stroke(m) | Frequency(Hz) | Duty | Nominal no-slip(cm/s) | Actual COM(cm/s) | Replay match |', '|---|---:|---:|---:|---:|---:|---|']
    for r in reports:lines.append(f"|{r['label']}|{r['nominal_stroke_m']:.5f}|{r['frequency_hz']:.4f}|{r['duty_factor']:.4f}|{100*r['nominal_no_slip_stance_speed_m_s']:.4f}|{100*r['actual_com_speed_m_s']:.4f}|{r['replay_reproduced_reference']}|")
    lines+=['','The gentle lift command itself asks for much less travel per second. The nominal large-step/faster-cycle case provides a causal check that larger commanded stride/frequency can increase true-lift speed without changing motor physics. Its short trial is not a replacement for30/60-second qualification. Do not infer insufficient hardware torque from the slower search result alone.',
        '', 'Tracking error, torque saturation and slip coexist; percentages are diagnostics, not proof that changing a single actuator assumption would recover all lost speed. See the separate controlled actuator-sensitivity study for causal changes. Body weight shifting and unequal leg scaling mean nominal stroke*f/duty is not a strict whole-robot speed bound.',
        '', 'Per-case diagnosis.json contains actual FK stance displacements, contact-slip integrals, RMS joint/pin tracking errors, waveform lag and separate braking-demand clipping. Full actual world pin paths and raw/limited/measured joint traces are in CSV. Source files and exact replay comparisons are archived in each case.']
    (OUT/'README.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')


if __name__=='__main__':main()
