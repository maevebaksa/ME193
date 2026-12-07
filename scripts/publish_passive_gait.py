"""Prepare model-separated controller data from the verified passive-foot study."""
import argparse,copy,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.shared import validate_gait
from me193.sim.gaits import sample

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study',default='artifacts/cad_quadruped_bracket')
    parser.add_argument('--gaits-dir',default='gaits/cad-bracket')
    parser.add_argument('--config-output',default='configs/robot-cad-bracket.json')
    parser.add_argument('--gait-id',default='bracket-four-leg-fast')
    args=parser.parse_args();study=Path(args.study)
    selection=json.loads((study/'final_selection.json').read_text())
    for duration in ('30','60'):
        m=selection['winner']['metrics'][duration]
        if not (m.get('feet_never_inverted') is True and not m['fallen'] and m['speed_m_s']>0 and
            m['phase_aligned_base_speed_m_s']>0 and abs(m['final_heading_change_deg'])<=15 and
            m['maximum_heading_error_deg']<=20 and abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m']) and
            m['minimum_joint_limit_margin_rad']>=.02):
            raise ValueError('Publication requires orientation-qualified 30 and 60 second trials')
    source=study/'finalist.json'
    gait=json.loads(source.read_text());gait['id']=args.gait_id;gait['name']='Four-leg crawl · grippy pads on ALL feet'
    certified=selection['winner']['source']['gait']
    if any(gait[key]!=certified[key] for key in ('model_id','frequency_hz','joints','trajectory')):
        raise ValueError('Published commands differ from the qualified selection')
    if any(m['model_id']!=gait['model_id'] for m in selection['winner']['metrics'].values()):
        raise ValueError('Qualification model differs from the gait model')
    slew=float(gait.get('metadata',{}).get('target_slew_rad_s',1.))
    if not .05<=slew<=5. or any(abs(m['paddle_slew_rad_s']-slew)>1e-9 for m in selection['winner']['metrics'].values()):
        raise ValueError('Published target slew differs from the verified trials')
    gait['metadata']['pad_setup']='Grippy pads on all four feet, including edges. Not for slippery rear pads.'
    validate_gait(gait)
    out=Path(args.gaits_dir);out.mkdir(exist_ok=True)
    (out/'four-leg-fast.json').write_text(json.dumps(gait,indent=2)+'\n')
    config=json.loads(Path('configs/robot-cad.json').read_text())
    config['model_id']=gait['model_id'];config['default_gait']=gait['id'];config['calibrated']=False
    config['gait_slew_rad_s']=slew
    config['home']=sample(gait,0.)
    config['pad_setup']=gait['metadata']['pad_setup']
    for name in ('startup','home'):
        config['scripts'][name]=[{'command':'pose','positions':copy.deepcopy(config['home']),'duration_s':3.}]
    config['calibration_note']+=' Feet have four passive pins, not servo IDs. This profile uses the corrected passive-foot model; do not import old rigid-foot gait programming.'
    Path(args.config_output).write_text(json.dumps(config,indent=2)+'\n')

if __name__=='__main__':main()
