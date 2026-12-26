"""Generate publication plots and statistics only from preserved full-sequence results."""
import csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'report/assets';OUT.mkdir(parents=True,exist_ok=True)
BASE=ROOT/'evidence/office_four_methods';FAST=ROOT/'evidence/hybrid_full'
plt.rcParams.update({'font.size':9,'axes.grid':True,'grid.alpha':.25})
labels=['Nister 5pt','8pt + refit','Known-R 2pt','Arun RGB-D']
rows=[list(csv.DictReader((BASE/f'method_{i}/rpe.csv').open())) for i in range(4)]
hybrid=list(csv.DictReader((FAST/'backend/metrics.csv').open()))
assert all(len(r)==3889 for r in rows+[hybrid])
start=int(next(csv.DictReader((BASE/'input_stamps.csv').open()))['stamp_ns'])
def values(r,key):return np.array([float(x[key]) for x in r])
def time(r):return (values(r,'stamp_ns')-start)*1e-9
def save(fig,name):
    fig.tight_layout()
    for ext in ['pdf','png']:fig.savefig(OUT/(name+'.'+ext),dpi=190)
    plt.close(fig)
for key,name,ylabel in [('rotation_chordal','required_rotation','Rotation chordal error'),('translation_error','required_direction','Unit translation direction L2')]:
    fig,ax=plt.subplots(figsize=(3.45,2.7))
    for i in range(3):
        y=values(rows[i],key)
        if key=='translation_error':y=np.where(values(rows[i],'baseline_m')>=.001,y,np.nan)
        ax.plot(time(rows[i]),y,lw=.6,label=labels[i])
    ax.set(xlabel='Time since first RGB frame (s)',ylabel=ylabel);ax.legend(fontsize=7);save(fig,name)
fig,axes=plt.subplots(2,1,figsize=(3.45,3.5),sharex=True)
for ax,key,label in zip(axes,['rotation_chordal','translation_error'],['Rotation chordal','Translation error (m)']):
    ax.plot(time(rows[3]),values(rows[3],key),lw=.6);ax.set_ylabel(label)
axes[1].set_xlabel('Time (s)');save(fig,'arun_errors')
fig,ax=plt.subplots(figsize=(3.45,2.6))
for label,r in [('5pt',rows[0]),('8pt + refit',rows[1]),('Hybrid',hybrid)]:
    x=np.sort(values(r,'translation_error')[values(r,'baseline_m')>=.001]);ax.plot(x,np.arange(1,len(x)+1)/len(x),label=label)
ax.set(xlabel='Unit direction L2',ylabel='Cumulative fraction',xlim=(0,2));ax.legend();save(fig,'hybrid_cdf')
stats=[]
for i,r in enumerate(rows):
    x=values(r,'translation_error')
    if i!=3: x=x[values(r,'baseline_m')>=.001]
    angle=values(r,'rotation_rad')*180/np.pi
    row=dict(method=labels[i],rotation_frames=len(r),direction_or_metric_frames=len(x),
       rotation_median_deg=float(np.median(angle)),rotation_p95_deg=float(np.percentile(angle,95)),
       translation_unit='m' if i==3 else 'unit_direction_L2',translation_median=float(np.median(x)),translation_p95=float(np.percentile(x,95)),
       rotation_below_reference_fraction=float(np.mean(angle<(0.1 if i==3 else 1))),
       translation_below_reference_fraction=float(np.mean(x<(0.1 if i in [2,3] else .5))))
    # Arun's official normalized-direction expectation is not the same as a 0.1 m threshold.
    if i==3:row['translation_reference_note']='0.1 m is descriptive only; not a claim of meeting normalized 0.1 direction expectation'
    stats.append(row)
(OUT/'method_statistics.json').write_text(json.dumps(stats,indent=2)+'\n')
with (OUT/'method_statistics.csv').open('w') as f:
    fields=sorted(set().union(*(r.keys() for r in stats)));w=csv.DictWriter(f,lineterminator="\n",fieldnames=fields);w.writeheader();w.writerows(stats)
manifest=dict(source_four_methods=str(BASE.relative_to(ROOT)),source_hybrid=str(FAST.relative_to(ROOT)),no_new_estimation=True,
               frames=3890,pairs=3889,direction_statistic_baseline_min_m=.001,excluded_from_direction_statistics_only=2)
(OUT/'PROVENANCE.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(stats,indent=2));print('REPORT_ASSETS',OUT)
