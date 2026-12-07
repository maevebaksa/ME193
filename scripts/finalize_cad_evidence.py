# HISTORICAL rigid-foot workflow. Current physics: run_quadruped_study.py, run_passive_extras.py and build_milestone_folders.py.
"""Refresh slide-ready CAD evidence after the study runs have finished."""
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.evidence import export


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=Path('artifacts/cad_runs')
    out=export(root/'slide_assets','models/cad/robot.xml','models/cad/robot.urdf',trial_root=root)
    fig,axes=plt.subplots(1,2,figsize=(14,6))
    paths=[Path('artifacts/cad_inspection/assembly_preview.png'),out/'robot_render.png']
    # The first panel is the CAD-derived assembly rendering, not a physical photo.
    for ax,path,title in zip(axes,paths,['CAD assembly geometry','Articulated MuJoCo model']):
        ax.imshow(plt.imread(path));ax.set_title(title);ax.axis('off')
    fig.suptitle('ME193 — supplied STEP geometry in the articulated simulation')
    fig.text(.5,.03,'Physical robot photograph not supplied. Mass/contact/servo parameters include estimates.',ha='center')
    fig.tight_layout(rect=(0,.06,1,.95));fig.savefig(out/'cad_sim_comparison.png',dpi=160);plt.close(fig)
    for folder in (Path('artifacts/cad_runs_sliding'),):
        if (folder/'summary.json').exists():
            # Same model: reuse per-link evidence; export this study’s distinct sequences.
            export(folder/'slide_assets','models/cad/robot.xml','models/cad/robot.urdf',trial_root=folder)
    print(out)


if __name__=='__main__':main()
