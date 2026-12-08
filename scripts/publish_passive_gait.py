"""Prepare model-separated controller data from the verified passive-foot study."""
import argparse,copy,hashlib,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.shared import validate_gait
from me193.sim.gaits import sample

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study',default='artifacts/cad_quadruped_bracket')
    parser.add_argument('--gaits-dir',default='gaits/cad-bracket')
    parser.add_argument('--config-output',default='configs/robot-cad-bracket.json')
    parser.add_argument('--profile',default='models/cad_bracket/profile.json',help='Exact model joint bounds to install in the robot profile')
    parser.add_argument('--gait-id',default='bracket-four-leg-fast')
    parser.add_argument('--gait-name',default='Four-leg crawl · grippy pads on ALL feet')
    parser.add_argument('--filename',default='four-leg-fast.json')
    parser.add_argument('--require-lift',action='store_true',help='Require independently measurable all-four-foot lift in both long trials')
    parser.add_argument('--no-config',action='store_true',help='Publish an alternative without replacing the default robot configuration')
    parser.add_argument('--disable-turning',action='store_true',help='Reject turn commands for a gait with failed turning trials')
    args=parser.parse_args();study=Path(args.study)
    if Path(args.filename).name!=args.filename or not args.filename.endswith('.json'):
        raise ValueError('Gait filename must be a local JSON filename')
    selection=json.loads((study/'final_selection.json').read_text())
    for duration in ('30','60'):
        m=selection['winner']['metrics'][duration]
        if not (m['duration_s']>=float(duration) and m.get('feet_never_inverted') is True and not m['fallen'] and m['speed_m_s']>0 and
            m['phase_aligned_base_speed_m_s']>0 and abs(m['final_heading_change_deg'])<=15 and
            m['maximum_heading_error_deg']<=20 and abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m']) and
            m['minimum_joint_limit_margin_rad']>=.02):
            raise ValueError('Publication requires orientation-qualified 30 and 60 second trials')
        if args.require_lift:
            from scripts.build_milestone_folders import qualifies_real_lift
            if not qualifies_real_lift(m):
                raise ValueError('Lift publication requires measured clearance and unloading for every foot in both long trials')
    source=study/'finalist.json'
    gait=json.loads(source.read_text());gait['id']=args.gait_id;gait['name']=args.gait_name
    certified=selection['winner']['source']['gait']
    if any(gait[key]!=certified[key] for key in ('model_id','frequency_hz','joints','trajectory')):
        raise ValueError('Published commands differ from the qualified selection')
    if any(m['model_id']!=gait['model_id'] for m in selection['winner']['metrics'].values()):
        raise ValueError('Qualification model differs from the gait model')
    slew=float(gait.get('metadata',{}).get('target_slew_rad_s',1.))
    if not .05<=slew<=5. or any(abs(m['paddle_slew_rad_s']-slew)>1e-9 for m in selection['winner']['metrics'].values()):
        raise ValueError('Published target slew differs from the verified trials')
    gait['metadata']['pad_setup']='Grippy pads on all four feet, including edges. Not for slippery rear pads.'
    arms={n:gait['trajectory']['frames'][0]['positions'][n] for n in ('arm_l','arm_r')}
    gait['metadata']['arm_pose_note']='Use Home/Startup after selection. Tested arm pose: '+', '.join(f'{n} {v:.3f} rad' for n,v in arms.items())+'. Manual arm changes can alter gait performance.'
    gait['metadata']['verified_lift_clear']=bool(args.require_lift)
    if args.disable_turning:gait['metadata']['allow_turning']=False
    validate_gait(gait)
    profile_path=Path(args.profile);profile=json.loads(profile_path.read_text())
    if profile['model_id']!=gait['model_id']:
        raise ValueError('Robot profile model differs from the qualified gait')
    profile_hash=hashlib.sha256(profile_path.read_bytes()).hexdigest()
    if any(m.get('profile_sha256')!=profile_hash for m in selection['winner']['metrics'].values()):
        raise ValueError('Robot profile differs from the exact qualified model profile')
    out=Path(args.gaits_dir);out.mkdir(exist_ok=True)
    (out/args.filename).write_text(json.dumps(gait,indent=2)+'\n')
    if args.no_config:return
    config=json.loads(Path('configs/robot-cad.json').read_text())
    for name,joint in config['joints'].items():
        joint['min_rad']=profile['joints'][name]['min_rad']
        joint['max_rad']=profile['joints'][name]['max_rad']
    config['model_id']=gait['model_id'];config['default_gait']=gait['id'];config['calibrated']=False
    config['gait_slew_rad_s']=slew
    config['home']=sample(gait,0.)
    config['pad_setup']=gait['metadata']['pad_setup']
    for name in ('startup','home'):
        config['scripts'][name]=[{'command':'pose','positions':copy.deepcopy(config['home']),'duration_s':3.,'use_selected_gait':True}]
    config['calibration_note']+=' Feet have four passive pins, not servo IDs. Use only this exact model version; older gait programs may omit physical bracket restrictions.'
    Path(args.config_output).write_text(json.dumps(config,indent=2)+'\n')

if __name__=='__main__':main()
