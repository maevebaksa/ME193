"""Read-only post-settle motor demand analysis; no thermal/current inference or physics jobs."""
import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def analyze(trial,out,profile_path):
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 metrics=json.loads((trial/'metrics.json').read_text());profile=json.loads(profile_path.read_text())
 if metrics['profile_sha256']!=sha(profile_path):raise ValueError('Profile does not match recorded trial')
 with (trial/'telemetry.csv').open(newline='') as stream:rows=list(csv.DictReader(stream))
 time=np.array([float(r['time_s']) for r in rows]);mask=time>=metrics['settle_s'];time=time[mask]
 if len(time)<2 or np.any(np.diff(time)<=0):raise ValueError('Insufficient monotonic post-settle telemetry')
 stall=profile['actuator']['torque_limit_nm'];no_load=profile['actuator']['speed_limit_rad_s']
 joints=[k[:-3] for k in rows[0] if k.endswith('_Nm')];result={};total_power=np.zeros(len(time))
 for joint in joints:
  torque=np.array([float(r[joint+'_Nm']) for r in rows])[mask];speed=np.array([float(r[joint+'_rad_s']) for r in rows])[mask];power=torque*speed
  duration=time[-1]-time[0];integrate=np.trapezoid if hasattr(np,'trapezoid') else np.trapz
  result[joint]=dict(rms_torque_Nm=float(np.sqrt(integrate(torque**2,time)/duration)),max_abs_torque_Nm=float(abs(torque).max()),
   max_abs_speed_rad_s=float(abs(speed).max()),fraction_samples_at_least_90pct_stall=float(np.mean(abs(torque)>=.9*stall)),
   mean_signed_mechanical_power_W=float(integrate(power,time)/duration),mean_absolute_mechanical_power_W=float(integrate(abs(power),time)/duration),
   peak_absolute_mechanical_power_W=float(abs(power).max()),sampled_absolute_mechanical_work_J=float(integrate(abs(power),time)))
  total_power+=abs(power)
 out.mkdir(parents=True,exist_ok=True)
 fig,axes=plt.subplots(2,1,figsize=(12,8),layout='constrained');fig.get_layout_engine().set(rect=(0,.07,1,.93))
 x=np.arange(len(joints));torques=[result[j]['max_abs_torque_Nm'] for j in joints];rms=[result[j]['rms_torque_Nm'] for j in joints]
 axes[0].bar(x-.18,torques,width=.36,label='Sampled peak |torque|');axes[0].bar(x+.18,rms,width=.36,label='Time-weighted RMS torque')
 axes[0].axhline(stall,color='#ad4b43',linestyle='--',label=f'6 V stall reference {stall:.3f} N·m');axes[0].set_ylabel('Torque (N·m)');axes[0].legend()
 axes[1].bar(x,[result[j]['max_abs_speed_rad_s'] for j in joints]);axes[1].axhline(no_load,color='#ad4b43',linestyle='--',label=f'6 V no-load reference {no_load:.3f} rad/s');axes[1].set_ylabel('Peak |speed| (rad/s)');axes[1].legend()
 for ax in axes:ax.set_xticks(x,joints,rotation=25)
 fig.suptitle('Recorded motor demand: '+trial.name+'\nPost-settle samples; arms shown separately from eight leg joints')
 fig.text(.5,.015,'Stall torque and no-load speed are separate limits, not simultaneous capability. No continuous-duty or heat rating is inferred.',ha='center',fontsize=9)
 fig.savefig(out/'actuator_demand.png',dpi=160);plt.close(fig)
 fig,ax=plt.subplots(figsize=(11,4),layout='constrained');ax.plot(time,total_power,lw=.8);ax.set(xlabel='Trial time (s)',ylabel='Σ |torque × angular speed| (W)',title='Sampled absolute mechanical power — not electrical input power');fig.savefig(out/'sampled_mechanical_power.png',dpi=160);plt.close(fig)
 summary=dict(trial=trial.relative_to(ROOT).as_posix(),model_id=metrics['model_id'],settle_s=metrics['settle_s'],samples=len(time),sample_interval_median_s=float(np.median(np.diff(time))),
  sampled_window_s=[float(time[0]),float(time[-1])],stall_reference_Nm=stall,no_load_reference_rad_s=no_load,joints=result,
  sampled_total_absolute_work_J=sum(r['sampled_absolute_mechanical_work_J'] for r in result.values()),model_work_reference_J=metrics.get('absolute_mechanical_work_J'),
  work_note='Model work integrates actuator_force × actuator_velocity at physics steps. CSV reconstruction multiplies saved generalized actuator torque × joint qvel at approximately50Hz; MuJoCo post-step velocity staging and decimation differ. Both are post-settle, with small endpoint differences. Treat the physics-step model work as the reference; sampled work is not an exact energy audit.',
  limitations=['Approximately 50 Hz saved telemetry can miss sub-sample torque/speed peaks and saturation.','RMS torque is a mechanical demand descriptor, not a validated continuous servo rating.','Near-stall fraction is relative to catalog stall torque, not the speed-dependent envelope.','No current, efficiency, temperature, battery sag or thermal endurance is inferred.','Signed torque-times-speed includes braking; absolute work is not electrical energy.'],
  sources={p.relative_to(ROOT).as_posix():sha(p) for p in [trial/'metrics.json',trial/'telemetry.csv',profile_path,Path(__file__)]})
 (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
 (out/'README.md').write_text('# Recorded actuator demand\n\nPost-settle torque/speed samples from `'+summary['trial']+'`. See summary.json for per-joint RMS, peaks, near-stall fractions and mechanical power.\n\n'+'\n'.join('- '+s for s in summary['limitations'])+'\n\n'+summary['work_note']+'\n',encoding='utf-8')
 print(json.dumps({'trial':summary['trial'],'samples':len(time),'sampled_absolute_work_J':summary['sampled_total_absolute_work_J'],'model_work_reference_J':summary['model_work_reference_J']}))

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--trial',required=True);p.add_argument('--out',required=True);p.add_argument('--profile',default='models/cad_mass_v5/profile.json');a=p.parse_args()
 analyze((ROOT/a.trial).resolve(),(ROOT/a.out).resolve(),ROOT/a.profile)

if __name__=='__main__':main()
