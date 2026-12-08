"""Readable matched-pattern, arm-pose and final-variant comparison figures."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 root=Path('artifacts/cad_lift_search/cad_filtered_optimizer');pattern=json.loads((root/'pattern_comparison_tall/summary.json').read_text());fig,ax=plt.subplots(figsize=(9,5));x=np.arange(3);width=.34
 for kind,offset,color in [('crawl',-.17,'#326fa8'),('trot',.17,'#19876d')]:
  rows=[r for r in pattern['screens']if r['parameters']['pattern']==kind]
  bars=ax.bar(x+offset,[r['metrics']['speed_cm_s']for r in rows],width,label=kind.title(),color=color)
  for bar,r in zip(bars,rows):
   if not r['qualified']:bar.set_hatch('///');bar.set_alpha(.4)
   ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+.4,f"{bar.get_height():.2f}"+(' *'if not r['qualified']else''),ha='center',fontsize=10)
 ax.set(xticks=x,xticklabels=['0.8','1.0','1.2'],xlabel='Requested frequency (Hz)',ylabel='Measured COM speed (cm/s)',title='Paired family comparison at the same taller stance')
 ax.legend();ax.set_ylim(0,24);fig.text(.5,.015,'Same leg geometry, 6 V motors and 5 rad/s command cap. Crawl duty 0.777; trot duty 0.65. * Failed motion/lift gates.',ha='center',fontsize=9);fig.tight_layout(rect=[0,.045,1,1]);fig.savefig(root/'family_comparison.png',dpi=180);plt.close(fig)
 # Regenerate the separate single-seed CEM figure with a readable title.
 progress=json.loads((root/'pattern_comparison_tall/cem_progress.json').read_text());history=np.array(progress['history_m_s'])*100
 fig,ax=plt.subplots(figsize=(8,4.5));ax.plot(range(len(history)),history,marker='o',color='#19876d');ax.set(xlabel='CEM evaluations (0 = paired-screen winner)',ylabel='Best qualified COM speed (cm/s)',title='Separate trot refinement: 12 evaluations, seed 19367');ax.grid(alpha=.25);fig.tight_layout();fig.savefig(root/'pattern_comparison_tall/trot_cem_learning_curve.png',dpi=180);plt.close(fig)
 crawl=json.loads((root/'arm_comparison/comparison.json').read_text());trot=json.loads((root/'arm_comparison_trot/comparison.json').read_text());rows=[crawl['extended']['metrics']['30'],crawl['tucked']['metrics']['30'],trot['extended']['metrics']['30'],trot['tucked']['metrics']['30']]
 fig,ax=plt.subplots(figsize=(10,5));bars=ax.bar(['Crawl\nextended','Crawl\ntucked','Trot\nextended','Trot\ntucked'],[m['speed_cm_s']for m in rows],color=['#326fa8','#aaaaaa','#19876d','#ce8520']);bars[1].set_hatch('///')
 for bar,m in zip(bars,rows):ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+.4,f"{m['speed_cm_s']:.3f}",ha='center')
 ax.set(ylabel='30-second trial COM speed (cm/s)',title='Matched arm tests before supplementary refinement\nEach pair has identical leg commands');ax.set_ylim(0,27)
 fig.text(.5,.015,'Crawl tuck rejected: FL knee crossed its CAD limit and only 34.5% of FL cycles lifted. Trot tuck passed all gates.',ha='center',fontsize=9);fig.tight_layout(rect=[0,.045,1,1]);fig.savefig(root/'arm_comparison.png',dpi=180);plt.close(fig)
 selection=json.loads((root/'final_selection.json').read_text());leg=json.loads((root/'leg_selection.json').read_text());fast=selection['winner']['metrics']['60'];straight=leg['winner']['metrics']['60']
 fig,axes=plt.subplots(1,2,figsize=(10,4.5));labels=['Extended\nstraighter default','Tucked\nfastest tested'];colors=['#19876d','#ce8520']
 for ax,values,title,limit in [(axes[0],[straight['speed_cm_s'],fast['speed_cm_s']],'60-second COM speed (cm/s)',28),(axes[1],[straight['maximum_heading_error_deg'],fast['maximum_heading_error_deg']],'Maximum heading error (degrees)',20)]:
  bars=ax.bar(labels,values,color=colors)
  for bar,value in zip(bars,values):ax.text(bar.get_x()+bar.get_width()/2,value+.03*limit,f'{value:.3f}',ha='center')
  ax.set(title=title,ylim=(0,limit));ax.grid(axis='y',alpha=.2)
 fig.suptitle('Validated choices: straighter default and fastest tested');fig.tight_layout();fig.savefig(root/'variant_tradeoff.png',dpi=180);plt.close(fig)
 props=json.loads((root/'arm_comparison_trot/com_inertia_comparison.json').read_text());a=np.array(props['extended']['center_of_mass_base_frame_m'])*1000;b=np.array(props['tucked']['center_of_mass_base_frame_m'])*1000
 fig,ax=plt.subplots(figsize=(7,5));ax.scatter([a[0],b[0]],[a[2],b[2]],s=100,c=colors);ax.annotate('',xy=(b[0],b[2]),xytext=(a[0],a[2]),arrowprops=dict(arrowstyle='->',color='#555555'));ax.annotate('Extended',a[[0,2]],xytext=(8,-12),textcoords='offset points');ax.annotate('Tucked',b[[0,2]],xytext=(8,7),textcoords='offset points')
 ax.set(xlabel='Forward COM coordinate in base frame (mm)',ylabel='COM height in base frame (mm)',title='Arm tucking: unchanged mass, shifted COM\nPrescribed phase-zero pose; not a settled equilibrium');ax.margins(.4);ax.grid(alpha=.2);fig.tight_layout();fig.savefig(root/'arm_COM_shift.png',dpi=180);plt.close(fig)

if __name__=='__main__':main()
