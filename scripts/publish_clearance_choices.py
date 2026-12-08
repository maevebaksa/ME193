"""Publish qualified v4 choices, keeping the straighter trot as the drive default."""
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
STUDY=ROOT/'artifacts/cad_lift_search/cad_filtered_optimizer'


def publish(key,winner,name,*,default=False):
    folder=STUDY/'controller_publication'/key
    folder.mkdir(parents=True,exist_ok=True)
    (folder/'final_selection.json').write_text(json.dumps({'winner':winner},indent=2)+'\n')
    (folder/'finalist.json').write_text(json.dumps(winner['source']['gait'],indent=2)+'\n')
    command=[sys.executable,str(ROOT/'scripts/publish_passive_gait.py'),
             '--study',str(folder),'--gaits-dir','gaits/cad-clearance',
             '--config-output','configs/robot-cad-clearance.json',
             '--profile','models/cad_clearance/profile.json',
             '--gait-id','clearance-'+key,'--gait-name',name,
             '--filename',key+'.json','--require-lift']
    if not default:command.append('--no-config')
    if key.startswith('four-leg-'):command.append('--disable-turning')
    subprocess.run(command,cwd=ROOT,check=True)


def main():
    final=json.loads((STUDY/'final_selection.json').read_text())['winner']
    legs=json.loads((STUDY/'leg_selection.json').read_text())['winner']
    baseline={'source':{'gait':json.loads((STUDY/'baseline_60s/gait.json').read_text()),
                        'attribution':'Hand-selected rounded baseline; not an optimizer result'},
              'metrics':{str(d):json.loads((STUDY/f'baseline_{d}s/metrics.json').read_text()) for d in (30,60)}}
    publish('manual-baseline',baseline,'Hand-coded slow crawl - 60 mm / 0.4 Hz')
    if final['source']['gait']['trajectory']!=legs['source']['gait']['trajectory']:
        publish('four-leg-speed',final,'Four-leg trot - speed priority; tucked arm; more drift')
    publish('four-leg-fast',legs,'Four-leg trot - straight priority; extended arm',default=True)
    print('Drive default: straighter extended-arm trot. Faster qualified tuck is an optional choice.')


if __name__=='__main__':main()
