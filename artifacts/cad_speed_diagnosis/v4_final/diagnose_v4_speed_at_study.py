"""Replay the v4 baseline and extended-arm leg winner without changing physics."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts import diagnose_gait_speed as diagnostic


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--final-trial',required=True)
    parser.add_argument('--out',required=True)
    args=parser.parse_args()
    selected=json.loads((diagnostic.ROOT/args.final_trial/'gait.json').read_text())
    if any(frame['positions'][name]!=0 for frame in selected['trajectory']['frames'] for name in ('arm_l','arm_r')):
        raise ValueError('This comparison is specifically for the extended-arm leg winner')
    diagnostic.OUT=diagnostic.ROOT/args.out
    diagnostic.OUT.mkdir(parents=True,exist_ok=True)
    cases=[('Hand-coded baseline','artifacts/cad_lift_search/cad_filtered_optimizer/baseline_60s'),
           ('Selected optimized gait',args.final_trial)]
    reports=[]
    for label,trial in cases:
        folder=diagnostic.OUT/label
        if (folder/'diagnosis.json').exists():
            report=json.loads((folder/'diagnosis.json').read_text())
            if report['source_trial']!=str(Path(trial)):raise ValueError('Choose a fresh output directory for different inputs')
        else:
            report=diagnostic.diagnose(label,trial,'models/cad_clearance/robot.xml')
        if report['model_id']!='me193-cad-clearance-v4':raise ValueError('Only v4 comparisons belong here')
        reports.append(report)
    diagnostic.write(diagnostic.OUT/'summary.json',dict(cases=reports,classification='Read-only diagnostic replay; not optimizer evaluations'))
    (diagnostic.OUT/'diagnose_v4_speed_at_study.py').write_bytes(Path(__file__).read_bytes())
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    display_labels=['Hand-coded baseline','Extended-arm trot']
    x=np.arange(2)
    for offset,key,label in [(-.2,'nominal_no_slip_stance_speed_m_s','Stroke × frequency / duty'),(.2,'actual_com_speed_m_s','Measured COM speed')]:
        values=[100*r[key] for r in reports]
        axes[0].bar(x+offset,values,.4,label=label)
        for xx,value in zip(x+offset,values):axes[0].text(xx,value+.2,f'{value:.2f}',ha='center')
    axes[0].set(xticks=x,xticklabels=display_labels,ylabel='Speed (cm/s)',title='Commanded stance travel and measured speed')
    axes[0].legend(fontsize=8)
    for i,leg in enumerate(diagnostic.LEGS):
        axes[1].bar(x+(i-1.5)*.2,[100*r['foot_kinematics'][leg]['mean_loaded_contact_slip_speed_m_s'] for r in reports],.2,label=dict(fl='FL',fr='FR',rl='BL',rr='BR')[leg])
    axes[1].set(xticks=x,xticklabels=display_labels,ylabel='Contact material slip speed (cm/s)',title='Loaded contact slip magnitude')
    axes[1].legend(ncol=4)
    for ax in axes:ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.suptitle('V4 baseline versus extended-arm trot, before the arm-pose comparison')
    fig.savefig(diagnostic.OUT/'v4_speed_comparison.png',dpi=170);plt.close(fig)
    lines=['# Corrected-model speed diagnosis','',
           'Both 60-second replays preserve the exact original commands, model and motor physics. Their recorded metrics must reproduce before this report is generated. These are diagnostic evaluations, separate from optimizer learning curves.','',
           '| Gait | Stroke (mm) | Frequency (Hz) | Duty | Stance reference (cm/s) | Measured COM (cm/s) |',
           '|---|---:|---:|---:|---:|---:|']
    for label,r in zip(display_labels,reports):lines.append(f"| {label} | {1000*r['nominal_stroke_m']:.2f} | {r['frequency_hz']:.4f} | {r['duty_factor']:.4f} | {100*r['nominal_no_slip_stance_speed_m_s']:.4f} | {100*r['actual_com_speed_m_s']:.4f} |")
    lines+=['','Larger steps, faster cycling and support coordination explain the higher requested travel rate. This comparison changes several gait parameters together, so it does not isolate one cause. The motor envelope and 6 V supply assumption are unchanged.','',
            'The stroke × frequency / duty value is a reference, not a strict robot speed ceiling: leg scaling, body shifts, tracking and contact motion all matter. Contact slip is calculated at contact points, rather than treating ankle-pin movement as slip. Lifting the feet during swing does not imply zero slip during stance.','',
            'Per-case diagnosis.json and CSV files retain RMS joint tracking errors, torque-demand clipping, rate-limit activity, FK pin tracking and contact slip. Their notes about the earlier short large-step trial refer to the shared diagnostic implementation; both trials in this report are the explicitly identified v4 60-second trials. This remains simulation evidence, not measured hardware speed.']
    (diagnostic.OUT/'README.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')


if __name__=='__main__':main()
