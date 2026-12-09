"""Opt-in local-outward-at-120 profile migration. Never starts a robot or service."""
import argparse
import copy
from datetime import datetime,timezone
import json
import math
import os
from pathlib import Path
import tempfile
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.robot.standing import FORWARD120_MODEL,forward120_ik,standing_pose
from me193.leg_coordinates import robot_to_local_x,planar_ik
from me193.robot.hardware import validate_config
from me193.shared import LOGICAL_SERVO_IDS,validate_gait


def make_gaits(repo):
    repo=Path(repo)
    profile={'legs': {'fl': {'knee_vector_m': [0.14095334041853488, -8.326672684688674e-17, -0.00653713811799801], 'toe_vector_m': [0.07148426453202583, 0.00021491516104073238, -0.14537537592148778]}, 'rl': {'knee_vector_m': [-0.14093436109580043, -1.0880185641326534e-14, -0.006934279600438745], 'toe_vector_m': [-0.030801048009440446, -0.00021491516104099606, -0.15904494793507687]}, 'rr': {'knee_vector_m': [-0.14103223241497598, 8.354428260304303e-15, -0.004526339529187191], 'toe_vector_m': [-0.04101888227554776, -0.0002149151610421618, -0.1567209344418573]}, 'fr': {'knee_vector_m': [0.14094047868816478, -1.4882022031370568e-08, -0.0068088043786899925], 'toe_vector_m': [0.06726704192621491, 0.00021491516104077402, -0.14737416690348507]}}}
    result={}
    for choice in ('four-leg-fast','four-leg-speed','manual-baseline'):
        source=json.loads((repo/f'gaits/cad-clearance/{choice}.json').read_text(encoding='utf-8'))
        gait=copy.deepcopy(source)
        gait['id']='hardware-outward120-'+choice
        gait['name']=source['name'][:95]+' (outward 120 reference)'
        gait['model_id']=FORWARD120_MODEL
        gait['metadata']={'allow_turning':False,'target_slew_rad_s':source.get('metadata',{}).get('target_slew_rad_s',5.),'source_gait_id':source['id'],'coordinate_convention':'local-outward120-v2','front_outward_robot_x':1,'rear_outward_robot_x':-1,'verification':'Retargeted foot path only; old simulated speed, reserve and clearance results do NOT certify this elbow branch.'}
        for frame in gait['trajectory']['frames']:
            for leg,item in profile['legs'].items():
                h=frame['positions'][leg+'_hip'];k=frame['positions'][leg+'_knee']
                u=item['knee_vector_m'];v=item['toe_vector_m']
                x=u[0]*math.cos(h)+u[2]*math.sin(h)+v[0]*math.cos(h+k)+v[2]*math.sin(h+k)
                down=u[0]*math.sin(h)-u[2]*math.cos(h)+v[0]*math.sin(h+k)-v[2]*math.cos(h+k)
                a=math.hypot(u[0],u[2]);b=math.hypot(v[0],v[2])
                hip,knee=planar_ik(robot_to_local_x(leg,x),down,a,b)
                frame['positions'][leg+'_hip']=hip;frame['positions'][leg+'_knee']=knee
        for name in gait['joints']:
            values=[f['positions'][name] for f in gait['trajectory']['frames']]
            lo,hi=min(values),max(values)
            gait['joints'][name]={'offset_rad':(lo+hi)/2,'amplitude_rad':(hi-lo)/2,'phase_rad':0.}
        result[choice]=validate_gait(gait)
    return result


def convert_config(source, gaits=None):
    config=copy.deepcopy(source)
    if set(config['joints'])!=set(LOGICAL_SERVO_IDS):raise ValueError('Expected all ten mapped joints')
    for joint in config['joints'].values():
        zero=joint['zero_deg'];direction=joint['direction']
        if isinstance(zero,bool) or not isinstance(zero,(int,float)) or not math.isfinite(zero) or not 0<=zero<=240 or type(direction) not in (int,float) or direction not in (-1,1):
            raise ValueError('Invalid electrical center or direction')
        joint['min_rad'],joint['max_rad']=sorted(math.radians((a-zero)/direction) for a in (0,240))
        # Round inward only when radians->degrees puts an endpoint a floating
        # point ulp outside travel; do not weaken the hardware validator.
        for field in ('min_rad','max_rad'):
            while not 0<=zero+direction*math.degrees(joint[field])<=240:
                joint[field]=math.nextafter(joint[field],0.)
    config['model_id']=FORWARD120_MODEL
    config.setdefault('gait_speed_scale',.25)
    config['default_gait']='hardware-outward120-four-leg-fast'
    config['gait_slew_rad_s']=max(1.,config.get('gait_slew_rad_s',1.))
    config['calibration_note']='Owner-confirmed: at electrical center both links point locally outward (front +robotX, rear -robotX). Positive hip rotates locally down; positive knee bends further locally down. Existing calibrated directions and trims preserved. Limits are electrical travel only, NOT measured mechanical clearance.'
    pose=standing_pose(config);config['home']=pose
    for kind in ('home','startup'):
        config.setdefault('scripts',{})[kind]=[{'command':'pose','positions':dict(pose),'duration_s':5.}]
    validate_config(config)
    for gait in (gaits or {}).values():
        for name,spec in gait['joints'].items():
            joint=config['joints'][name]
            if spec['offset_rad']-spec['amplitude_rad']<joint['min_rad'] or spec['offset_rad']+spec['amplitude_rad']>joint['max_rad']:
                raise ValueError(f'Gait exceeds electrical travel for {name}; migration not written')
    return config


def migrate(repo):
    repo=Path(repo).resolve();path=repo/'configs/robot.local.json'
    original=path.read_bytes();source=json.loads(original);gaits=make_gaits(repo);updated=convert_config(source,gaits)
    # Require supplied bundle before altering the local profile.
    for choice,gait in gaits.items():
        supplied=validate_gait(json.loads((repo/f'gaits/forward120/{choice}.json').read_text(encoding='utf-8')))
        if not equivalent(supplied,gait):raise ValueError('Forward-120 gait bundle does not match this migration')
    # Earlier Deck uploads can leave hashed v1 files beside the tracked bundle.
    # Keep them in an archive, never load them as outward-v2 trajectories.
    obsolete=[]
    for candidate in (repo/'gaits/forward120').glob('*.json'):
        if candidate.is_symlink():raise ValueError('Active gait files must not be symlinks')
        data=json.loads(candidate.read_text(encoding='utf-8'))
        if data.get('model_id')!=FORWARD120_MODEL:obsolete.append(candidate)
    if obsolete:
        archive=repo/'gaits/archive-uploaded-prior-conventions'
        archive.mkdir(exist_ok=True)
        stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        for candidate in obsolete:candidate.rename(archive/(stamp+'-'+candidate.name))
    if updated==source:return {'changed':False,'config':str(path),'gaits':str(repo/'gaits/forward120')}
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    backup=path.with_name(path.name+'.backup-forward120-'+stamp)
    with backup.open('xb') as handle:handle.write(original)
    fd,name=tempfile.mkstemp(prefix='.forward120-',dir=path.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as handle:
            json.dump(updated,handle,indent=2);handle.write('\n');handle.flush();os.fsync(handle.fileno())
        os.replace(name,path)
    finally:
        if os.path.exists(name):os.unlink(name)
    return {'changed':True,'backup':str(backup),'config':str(path),'gaits':str(repo/'gaits/forward120')}


def equivalent(a,b):
    """Allow only libm roundoff across Windows/Pi, preserving exact schema."""
    if type(a) in (int,float) and type(b) in (int,float):
        return math.isclose(a,b,rel_tol=0,abs_tol=1e-12)
    if isinstance(a,dict) and isinstance(b,dict):
        return a.keys()==b.keys() and all(equivalent(a[k],b[k]) for k in a)
    if isinstance(a,list) and isinstance(b,list):
        return len(a)==len(b) and all(equivalent(x,y) for x,y in zip(a,b))
    return type(a) is type(b) and a==b


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--repo',type=Path,default=Path.cwd())
    parser.add_argument('--home',type=Path);parser.add_argument('--user');parser.add_argument('--unit-output',type=Path)
    args=parser.parse_args()
    if args.unit_output and (not args.home or not args.user):parser.error('--unit-output requires --home and --user')
    unit=None
    if args.unit_output:
        from scripts.install_pi_config import render_service,unit_quote
        repo=args.repo.resolve()
        unit=render_service(repo,args.home.resolve(),args.user)
        old=unit_quote(repo/'gaits/cad-clearance',True);new=unit_quote(repo/'gaits/forward120',True)
        if old not in unit:raise ValueError('Could not identify gait path in service template')
        unit=unit.replace(old,new)
    result=migrate(args.repo)
    if args.unit_output:args.unit_output.write_text(unit,encoding='utf-8')
    print(json.dumps(result,indent=2))
    print('No hardware or service was started. Use the printed gait directory with this profile.')
