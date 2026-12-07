"""Prepare model-separated controller data from the verified passive-foot study."""
import copy,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.shared import validate_gait
from me193.sim.gaits import sample

def main():
    source=Path('artifacts/cad_quadruped_passive/finalist.json')
    gait=json.loads(source.read_text());gait['id']='passive-four-leg-fast';gait['name']='Four-leg crawl · grippy pads on ALL feet'
    gait['metadata']['pad_setup']='Grippy pads on all four feet, including edges. Not for slippery rear pads.'
    validate_gait(gait)
    out=Path('gaits/cad-passive');out.mkdir(exist_ok=True)
    (out/'four-leg-fast.json').write_text(json.dumps(gait,indent=2)+'\n')
    config=json.loads(Path('configs/robot-cad.json').read_text())
    config['model_id']=gait['model_id'];config['default_gait']=gait['id'];config['calibrated']=False
    config['home']=sample(gait,0.)
    config['pad_setup']=gait['metadata']['pad_setup']
    for name in ('startup','home'):
        config['scripts'][name]=[{'command':'pose','positions':copy.deepcopy(config['home']),'duration_s':3.}]
    config['calibration_note']+=' Feet have four passive pins, not servo IDs. This profile uses the corrected passive-foot model; do not import old rigid-foot gait programming.'
    Path('configs/robot-cad-passive.json').write_text(json.dumps(config,indent=2)+'\n')

if __name__=='__main__':main()
