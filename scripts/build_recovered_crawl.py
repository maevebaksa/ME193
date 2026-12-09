"""Package the exact recovered trajectory as an opt-in controller test gait."""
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
    gait['metadata'].update(source_candidate='overnight_v1/hillclimber/0423',
        tested_speed_scale=.25,hardware_validated=False,
        verification='Passed nominal simulation gates with original feet and unrestricted CAD hinges; robustness holdouts incomplete. Physical test candidate only.')
    return validate_gait(gait)


if __name__=='__main__':
    (ROOT/'gaits/forward120/recovered-crawl.json').write_text(json.dumps(build(),indent=2)+'\n',encoding='utf-8',newline='\n')
