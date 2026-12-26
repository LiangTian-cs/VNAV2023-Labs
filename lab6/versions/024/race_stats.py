import sys,csv,json,rosbag,numpy as np
from pathlib import Path
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
d=Path(__file__).resolve().parent
root=Path(sys.argv[1]);s=json.loads((root/'SUMMARY.json').read_text())
t=np.genfromtxt(root/'input_stamps.csv',delimiter=',',names=True)['stamp_ns']*1e-9
print('input',len(t),'median/p95 step',np.percentile(np.diff(t),[50,95]))
pts=[];frames={}
with rosbag.Bag(s['input_bag']) as bag:
 for topic,m,w in bag.read_messages(topics=['/current_state','/tesse/left_cam/rgb/image_raw','/tesse/depth_cam/mono/image_raw']):
    ts=m.header.stamp.to_sec()
    if topic=='/current_state':
        a=m.pose.pose.position;pts.append([ts,a.x,a.y,a.z]);continue
    for j,k in enumerate([.17,.34,.46,.68]):
        if abs((ts-t[0])/(t[-1]-t[0])-k)<.009 and (j,m.encoding) not in frames:
            frames[j,m.encoding]=np.frombuffer(m.data,np.float32 if m.encoding=='32FC1' else np.uint8).reshape(m.height,m.width,-1).squeeze()
pts=np.array(pts)
gates=json.loads((Path('/root/autodl-tmp/vnav2023/lab4/experiments/FAST20_CLOSED_LOOP_R1/GATES_APERTURE.json')).read_text())
hits=[]
for g in gates:
 inv=np.array(g['local_from_world_ros']);p=pts[:,1:]@inv[:3,:3].T+inv[:3,3]
 z=(p[:,2]-g['center_local'][2])*g['forward_sign'];b=np.array(g['visual_hole_bounds_local'])
 for i in np.where((z[:-1]<0)&(z[1:]>=0))[0]:
    f=-z[i]/(z[i+1]-z[i]);u=p[i,:2]+f*(p[i+1,:2]-p[i,:2]);when=pts[i,0]+f*(pts[i+1,0]-pts[i,0])
    if np.all((u>=b[0])&(u<=b[1])) and (not hits or when>hits[-1][1]):hits.append([g['gate'],when]);break
print('gate center proxy in prior Lab4 geometry',hits)
(root/'centers.json').write_text(json.dumps(hits))
plt.rcParams.update({'font.size':8,'pdf.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
fig,ax=plt.subplots(2,4,figsize=(7,2.53),layout='constrained')
for j in range(4):
 for k,enc in enumerate(['rgb8','32FC1']):
    arr=frames.get((j,enc))
    if arr is not None:
        ax[k,j].imshow(arr,**({} if k==0 else dict(cmap='viridis',vmin=0,vmax=20)))
        if k:print('depth',j,np.nanpercentile(arr,[5,50,95]))
    ax[k,j].axis('off')
fig.savefig(root/'sensors.jpg',dpi=150)
fig,ax=plt.subplots(1,3,figsize=(7.1,2.05),layout='constrained')
common=None;data=[]
for i,(name,c) in enumerate(zip(['5pt','8pt','Known R','Arun'],['#115994','#c7511a','#058663','#822672'])):
 a=np.genfromtxt(root/f'method_{i}/rpe.csv',delimiter=',',names=True)
 q=np.rint(a['stamp_ns']).astype('int64')
 mask=(a['baseline_m']>=.001)&np.isfinite(a['translation_error'])
 common=set(q[mask]) if common is None else common&set(q[mask])
 print(name,len(a),'rotation deg',np.percentile(np.rad2deg(a['rotation_rad']),[50,95]),'valid translation',len(a) if i==3 else mask.sum(),'median and p95',np.percentile(a['translation_error'] if i==3 else a['translation_error'][mask],[50,95]),'matches',np.median(a['matches']))
 data.append((a,q))
 ax[0].scatter(q*1e-9-t[0],np.rad2deg(a['rotation_rad'])+1e-6,color=c,s=3,label=name)
 ax[1 if i<3 else 2].scatter(q[mask if i<3 else slice(None)]*1e-9-t[0],a['translation_error'][mask if i<3 else slice(None)],color=c,s=3)
print('intersect',len(common))
for a,q in data:
 sub=a[np.isin(q,list(common))]
 print(np.median(np.rad2deg(sub['rotation_rad'])),np.median(sub['translation_error']))
for i,u in enumerate(ax):
 u.set_xlabel('Time (s)');u.grid(alpha=.2)
 u.set_ylabel(['Rotation (deg) + 1e-6','Direction L2','Arun error (m)'][i])
 if i!=1:u.set_yscale('log')
ax[0].legend(ncol=2,fontsize=6,frameon=False,loc='lower center',bbox_to_anchor=(.5,1),handletextpad=.2,columnspacing=.4)
fig.savefig(root/'race.pdf')
