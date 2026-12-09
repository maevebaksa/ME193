"""Package the recovered motion with sub-servo-resolution UDP quantization."""
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from me193.shared import validate_gait


def build():
    source=ROOT/'artifacts/foot_catch_research/overnight_v1/hillclimber/0423/gait.json'
    gait=json.loads(source.read_text())
    gait['id']='hardware-outward120-recovered-crawl'
    gait['name']='Recovered crawl - original feet (TEST)'
    # Keep every frame and timestamp. 1e-5 rad is ~0.00057 degrees, far below
    # servo resolution, and keeps the existing JSON UDP envelope under 60 kB.
    for frame in gait['trajectory']['frames']:
        frame['positions']={n:round(v,5) for n,v in frame['positions'].items()}
    for name in gait['joints']:
        values=[f['positions'][name] for f in gait['trajectory']['frames']]
        lo,hi=min(values),max(values)
        gait['joints'][name]=dict(offset_rad=(lo+hi)/2,amplitude_rad=(hi-lo)/2,phase_rad=0.)
    gait['metadata'].update(source_candidate='overnight_v1/hillclimber/0423',
        packaging_angle_quantization_rad=.00001,
        tested_speed_scale=.25,hardware_validated=False,
        verification='Passed nominal simulation gates with original feet and unrestricted CAD hinges; robustness holdouts incomplete. Physical test candidate only.')
    return validate_gait(gait)


if __name__=='__main__':
    (ROOT/'gaits/forward120/recovered-crawl.json').write_text(json.dumps(build(),indent=2)+'\n',encoding='utf-8',newline='\n')
