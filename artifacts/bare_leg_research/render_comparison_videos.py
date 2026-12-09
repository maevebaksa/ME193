"""Sequential low-resolution visualizations of completed physics comparisons."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import hashlib,json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.optimize_foot_catch import write
source_path=ROOT/'scripts/bare_leg_sim.py';source=source_path.read_text(encoding='utf-8')
replacements={'height=480,width=720':'height=360,width=540','fps=20,codec=':'fps=10,codec=','next_video+=.05':'next_video+=.1'}
for old,new in replacements.items():
 assert source.count(old)==1,(old,source.count(old))
 source=source.replace(old,new)
out=ROOT/'artifacts/bare_leg_research/videos';out.mkdir(exist_ok=True)
(out/'render_runner_source.py').write_text(source,encoding='utf-8',newline='\n')
write(out/'manifest.json',dict(original_runner_sha256=hashlib.sha256(source_path.read_bytes()).hexdigest(),render_copy_sha256=hashlib.sha256(source.encode()).hexdigest(),replacements=replacements,
 note='Only rendering resolution and frame cadence changed. One-cycle visualizations, NOT four-cycle qualification results. Qualification evidence under final_v1. Executed with original __file__ so model resolution unchanged.'))
namespace={'__name__':'bare_leg_visualization','__file__':str(source_path)};exec(compile(source,str(source_path),'exec'),namespace)
trial=namespace['run_trial'];tasks=[('hinged',ROOT/'gaits/forward120/supported-crawl.json','hinged',1.8,.25),
 ('bare',ROOT/'artifacts/bare_leg_research/final_v1/comparison/fast_bare_mu06/gait.json','bare',.6,1.),
 ('lowerlean',ROOT/'artifacts/bare_leg_research/final_v1/comparison/lowerlean_bare_mu06/gait.json','bare',.6,1.)]
for name,path,mode,mu,scale in tasks:
 print('VIDEO',name,flush=True);g=json.loads(path.read_text());folder=out/name;write(folder/'gait.json',g)
 m=trial(g,foot_mode=mode,duration=3+1.005/(g['frequency_hz']*scale),scale=scale,mu=mu,timestep=.0005,record_dir=folder,video=True)
 write(folder/'visualization.json',dict(visualization_only=True,qualification_results='../../final_v1',metrics=m));print('VIDEO_DONE',name,flush=True)
write(out/'complete.json',dict(complete=True,clips=[t[0] for t in tasks]));print('COMPLETE',flush=True)
