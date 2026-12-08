"""Compare measured 60-second turn holdouts; no physics or selection changes."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path('artifacts/cad_turn_v2')

def read(path):return json.loads(path.read_text(encoding='utf-8'))

def main():
    rows=[]
    for direction in ('left','right'):
        baseline=ROOT/'baselines'/('left_60s'if direction=='left'else'right_tight_60s')/'metrics.json'
        paths=[('Prior matched baseline',baseline)]
        study=ROOT/'studies'/(direction+'_strict')
        if(study/'validation.json').exists():
            v=read(study/'validation.json')
            for i,r in enumerate(v):paths.append((f'Short-score rank {i+1}',Path(r['folders']['60'])/'metrics.json'))
        additional=study/'additional_validation/summary.json'
        if additional.exists():
            for r in read(additional):paths.append(('Low-drift '+Path(r['source_path']).stem.split('_')[-1],Path(r['folder'])/'metrics.json'))
        if direction=='right':paths.append(('Compact CEM fallback',ROOT/'exploratory/right_midpoint/nominal60/metrics.json'))
        base=read(baseline);base_rate=abs(base['unwrapped_heading_change_deg'])/base['measured_interval_s'];base_exc=base['stability']['max_com_excursion_m']
        for label,path in paths:
            if not path.exists():continue
            m=read(path);sign=1 if direction=='left'else-1
            rate=sign*m['unwrapped_heading_change_deg']/m['measured_interval_s'];exc=m['stability']['max_com_excursion_m']
            physical=not m['fallen'] and m['feet_never_inverted'] and m['foot_lift']['all_feet_lift'] and m['minimum_joint_limit_margin_rad']>=.03 and m['maximum_body_tilt_deg']<=10 and m['stability']['nonfoot_ground_contact_steps']==0
            rows.append(dict(direction=direction,label=label,metrics_path=str(path),signed_yaw_deg_s=rate,max_com_excursion_m=exc,
                physical_gates_pass=physical,beats_baseline_speed_and_excursion=physical and rate>base_rate and exc<base_exc))
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    for ax,direction in zip(axes,('left','right')):
        subset=[r for r in rows if r['direction']==direction];baseline=next(r for r in subset if r['label']=='Prior matched baseline')
        ax.axvline(baseline['max_com_excursion_m']*100,color='gray',ls='--',lw=1)
        ax.axhline(baseline['signed_yaw_deg_s'],color='gray',ls='--',lw=1)
        for i,r in enumerate(subset):
            color='#007f7b'if r['beats_baseline_speed_and_excursion']else('#888888'if r['physical_gates_pass']else'#b14444')
            ax.scatter(r['max_com_excursion_m']*100,r['signed_yaw_deg_s'],color=color,s=40)
            offset=(4,5 if i%2 else -13);align='left'
            if r['label']=='Prior matched baseline':offset=(4,8)
            if r['label']=='Short-score rank 1':offset=(-5,8);align='right'
            if r['label']=='Short-score rank 2':offset=(-5,9);align='right'
            if direction=='right'and r['label']=='Low-drift 0050':offset=(5,-16)
            if direction=='left'and r['label']=='Short-score rank 2':offset=(-5,-14);align='right'
            ax.annotate(r['label'],(r['max_com_excursion_m']*100,r['signed_yaw_deg_s']),xytext=offset,textcoords='offset points',fontsize=7,ha=align)
        ax.set(title=direction.capitalize()+' turn: faster and closer to origin',xlabel='Maximum COM excursion (cm)',ylabel='Signed yaw rate (degrees/s)');ax.grid(alpha=.2)
    fig.suptitle('Matched V5 / 50 Hz / 60-second holdouts\nGreen improves both baseline metrics; red fails lift or another physical gate. Robustness assessed separately.')
    fig.savefig(ROOT/'studies/holdout_comparison.png',dpi=180);plt.close(fig)
    (ROOT/'studies/holdout_comparison.json').write_text(json.dumps(rows,indent=2)+'\n',encoding='utf-8')

if __name__=='__main__':main()
