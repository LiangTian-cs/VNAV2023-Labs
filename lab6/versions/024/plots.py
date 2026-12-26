from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
d=Path(__file__).resolve().parent
plt.rcParams.update({'font.size':8,'pdf.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
a=np.genfromtxt(d.parents[1]/'evidence/024/single.csv',delimiter=',',skip_header=1,usecols=range(6))
t=(a[:,0]-a[0,0])/1e9
fig,axes=plt.subplots(1,2,figsize=(7,1.98),layout='constrained')
for idx,ax in enumerate(axes):
 for k,color,label in [(2,'#cc571e','One draw'),(4,'#176199','RANSAC + refinement')]:
    ax.scatter(t,a[:,idx+k],s=.45,alpha=.72,c=color,label=label,rasterized=True)
 ax.set_xlabel('Time from first pair (s)')
 ax.set_ylabel(['Rotation, chordal','Direction, L2'][idx])
 if idx==0:ax.set_yscale('log')
 ax.grid(alpha=.16)
axes[0].legend(markerscale=4,fontsize=6,loc='upper right',ncol=2,frameon=False)
fig.savefig(d/'one_draw.pdf',dpi=210)
x=np.genfromtxt(d.parents[1]/'evidence/office_four_methods/method_3/rpe.csv',delimiter=',',names=True)
assert len(x)==3889
print(np.percentile(x['translation_error'],[50,95,100]),np.percentile(x['rotation_rad'],[50,95])*180/np.pi)
fig,axes=plt.subplots(2,1,figsize=(3.35,2.05),sharex=True,layout='constrained')
t=(x['stamp_ns']-x['stamp_ns'][0])*1e-9
for a,key,scale,c,y in zip(axes,['rotation_chordal','translation_error'],[1,1000],['#146c90','#b3461d'],['Rot. chordal','Trans. (mm)']):
 a.plot(t,x[key]*scale,color=c,lw=.43)
 a.grid(alpha=.2);a.set_ylabel(y)
axes[1].set_xlabel('Time from first pair (s)')
fig.savefig(d/'arun_all.pdf')
