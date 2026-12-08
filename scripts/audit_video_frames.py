"""Stream-decode every movie frame and flag blank/corrupted or frozen frames."""
import argparse,hashlib,json
from pathlib import Path
import imageio.v2 as imageio
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--trial',required=True);a=p.parse_args();out=Path(a.trial);reader=imageio.get_reader(out/'gait.mp4')
rows=[];blank=[];last=None;repeat=0;maxrepeat=0;minmean=1e9;minimum=None;shape=None
for index,frame in enumerate(reader):
 if frame.ndim!=3 or frame.shape[2]!=3:raise ValueError('Unexpected video frame shape')
 if shape is None:shape=frame.shape
 if frame.shape!=shape:raise ValueError('Movie dimensions changed')
 mean=float(frame.mean());std=float(frame.std());dark=float(np.mean(np.max(frame,axis=2)<3))
 if mean<2 or std<1 or dark>.999:blank.append(index)
 digest=hashlib.sha256(frame.tobytes()).hexdigest();repeat=repeat+1 if digest==last else 1;maxrepeat=max(maxrepeat,repeat);last=digest
 if mean<minmean:minmean=mean;minimum=frame.copy();minindex=index
 rows.append(dict(frame=index,mean=mean,std=std,dark_fraction=dark))
reader.close();imageio.imwrite(out/'minimum_brightness_frame.png',minimum)
result=dict(frames=len(rows),dimensions=list(shape),minimum_mean_brightness=minmean,minimum_mean_frame=minindex,maximum_mean_brightness=max(r['mean']for r in rows),blank_or_uniform_frames=blank,longest_identical_frame_run=maxrepeat,passed=not blank and maxrepeat<30,scope='All frames decoded; blank/uniform pixel checks and exact repeated-frame detection. Visual inspection remains separate.')
(out/'all_frame_audit.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8');print(json.dumps(result))
if not result['passed']:raise ValueError('Video audit failed')
