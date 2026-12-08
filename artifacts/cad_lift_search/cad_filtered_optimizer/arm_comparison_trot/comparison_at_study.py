"""Matched arm-pose comparison after leg optimization; never changes leg commands."""
from pathlib import Path
import sys,json,copy,argparse
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies
from scripts.run_quadruped_study import write

def mass_properties(gait):
 import mujoco,numpy as np
 model=mujoco.MjModel.from_xml_path('models/cad_clearance/robot.xml');data=mujoco.MjData(model);data.qpos[:3]=0.
 pose=gait['trajectory']['frames'][0]['positions']
 for name,value in pose.items():data.qpos[model.jnt_qposadr[model.joint(name).id]]=value
 for leg in ('fl','fr','rl','rr'):data.qpos[model.jnt_qposadr[model.joint(leg+'_foot_pin').id]]=-pose[leg+'_hip']-pose[leg+'_knee']
 mujoco.mj_forward(model,data);mass=float(model.body_mass.sum());center=(model.body_mass[:,None]*data.xipos).sum(axis=0)/mass;inertia=np.zeros((3,3))
 for i in range(1,model.nbody):
  R=data.ximat[i].reshape(3,3);delta=data.xipos[i]-center;inertia+=R@np.diag(model.body_inertia[i])@R.T+model.body_mass[i]*(np.dot(delta,delta)*np.eye(3)-np.outer(delta,delta))
 return dict(total_mass_kg=mass,center_of_mass_base_frame_m=center.tolist(),inertia_about_COM_in_base_axes_kg_m2=inertia.tolist(),condition='Prescribed phase-zero configuration, base frame origin; feet initialized sole-down; not a settled equilibrium')

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--suffix',default='');args=parser.parse_args()
 root=Path('artifacts/cad_lift_search/cad_filtered_optimizer');selection=json.loads((root/'final_selection.json').read_text());winner=selection['winner'];original=winner['source']['gait'];profile=json.loads(Path('models/cad_clearance/profile.json').read_text());out=root/('arm_comparison'+args.suffix);out.mkdir(exist_ok=True)
 if (out/'source_gait.json').exists() and json.loads((out/'source_gait.json').read_text())!=original:raise ValueError('Arm comparison belongs to a different frozen leg gait')
 write(out/'source_gait.json',original);write(out/'extended_reference.json',winner)
 parameters=copy.deepcopy(winner['source']['parameters']);parameters['arm_pose']={'arm_l':-.6,'arm_r':-.6};g=make_quadruped_gait(profile,**parameters);g['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.)
 for a,b in zip(original['trajectory']['frames'],g['trajectory']['frames']):
  assert a['phase']==b['phase']
  for name in a['positions']:
   if not name.startswith('arm_'):assert a['positions'][name]==b['positions'][name],name
 write(out/'com_inertia_comparison.json',dict(extended=mass_properties(original),tucked=mass_properties(g)))
 write(out/'tucked_gait.json',g);checks={};dirs={}
 for duration in (30,60):
  folder=out/f'tucked_{duration}s';dirs[str(duration)]=str(folder)
  if (folder/'metrics.json').exists():
   assert json.loads((folder/'gait.json').read_text())==g;metrics=json.loads((folder/'metrics.json').read_text())
  else:metrics=run_trial(g,'models/cad_clearance/robot.xml',duration=duration,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=folder)
  checks[str(duration)]=metrics;print('Tucked',duration,metrics['speed_cm_s'],qualifies(metrics),flush=True)
  if not qualifies(metrics) or (duration==30 and metrics['speed_m_s']<=winner['metrics']['30']['speed_m_s']):break
 result=dict(extended=winner,tucked=dict(source=dict(parameters=parameters,gait=g,attribution='Matched post-optimizer arm-pose comparison; all eight leg command traces unchanged',leg_optimizer_source=winner['source']),metrics=checks,evidence_directories=dirs),qualified=len(checks)==2 and all(qualifies(m)for m in checks.values()),thirty_second_qualified=qualifies(checks['30']),long_test_run='60'in checks,long_test_policy='Run60s only if30s qualifies and exceeds matched extended-arm speed',CAD_clearance='Pending selected-stance entry and command/actual-cycle arm solid intersection scan',model_and_rate_identical=True,leg_command_traces_identical=True)
 write(out/'comparison.json',result)

if __name__=='__main__':main()
