"""Decode a gait movie and make travel/cycle frame sequences for slides."""
import argparse
import hashlib
import json
from pathlib import Path

import imageio.v2 as imageio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trial',required=True)
    parser.add_argument('--reference',help='Matching non-video trial for physics equivalence')
    args=parser.parse_args();out=Path(args.trial)
    metrics=json.loads((out/'metrics.json').read_text());gait=json.loads((out/'gait.json').read_text())
    movie=out/'gait.mp4';reader=imageio.get_reader(movie)
    meta=reader.get_meta_data();fps=float(meta['fps']);count=reader.count_frames()
    if abs(count/fps-metrics['duration_s'])>1/fps:raise ValueError('Movie length differs from trial')
    differences={}
    if args.reference:
        ref=Path(args.reference);reference=json.loads((ref/'metrics.json').read_text())
        if json.loads((ref/'gait.json').read_text())!=gait:raise ValueError('Movie gait differs from reference')
        for key in ('speed_m_s','forward_displacement_m','lateral_displacement_m','final_heading_change_deg',
                    'maximum_heading_error_deg','minimum_joint_limit_margin_rad','foot_lift','foot_orientation'):
            if metrics[key]!=reference[key]:differences[key]=[metrics[key],reference[key]]
        if differences:raise ValueError('Movie physics differs from reference: '+str(list(differences)))
    start=max(metrics['settle_s'],metrics['duration_s']*.6)
    period=1/gait['frequency_hz']
    sets=[('frame_sequence.png',np.linspace(metrics['settle_s'],metrics['duration_s']-1/fps,6),f"Progress through the {metrics['duration_s']:g}-second trial"),
          ('one_cycle_sequence.png',start+np.arange(6)*period/6,'Six frames within one gait cycle')]
    sampled={}
    for filename,times,title in sets:
        fig,axes=plt.subplots(2,3,figsize=(15,8.6),layout='constrained');actual=[]
        for ax,t in zip(axes.flat,times):
            index=min(count-1,round(float(t)*fps));actual.append(index/fps)
            frame=reader.get_data(index);ax.imshow(frame);ax.axis('off');ax.set_title(f't = {index/fps:.3f} s')
        fig.suptitle(title,fontsize=16);fig.savefig(out/filename,dpi=150);plt.close(fig)
        sampled[filename]=actual
    imageio.imwrite(out/'decoded_final_frame.png',reader.get_data(count-1));reader.close()
    record=dict(movie_sha256=hashlib.sha256(movie.read_bytes()).hexdigest(),frames=count,fps=fps,
                dimensions=meta['size'],duration_s=count/fps,reference=args.reference,physics_differences=differences,
                speed_cm_s=metrics['speed_cm_s'],all_feet_lift=metrics['foot_lift']['all_feet_lift'],sampled_times_s=sampled)
    (out/'video_validation.json').write_text(json.dumps(record,indent=2)+'\n')
    print(json.dumps(record))


if __name__=='__main__':main()
