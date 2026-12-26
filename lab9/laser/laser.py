"""Intel Research Lab CARMEN. Incremental correlative scan-to-map SLAM."""
from pathlib import Path
import numpy as np,cv2 as cv,json
from scipy.spatial import cKDTree
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
cv.setNumThreads(1)
d=Path(__file__).resolve().parent
scans=np.array([np.fromstring(line[7:].replace('nohost','0'),sep=' ') for line in (d/'full.clf').open() if line.startswith('FLASER ')])
assert scans.shape==(13631,190) and np.all(scans[:,0]==180)
odom=scans[:,184:187];ts=scans[:,187]
r=scans[:,1:181]
assert np.isfinite(scans[:,:188]).all()
def rot(a):
 c,s=np.cos(a),np.sin(a)
 return np.array([[c,-s],[s,c]])
def wrap(a):return (a+np.pi)%(2*np.pi)-np.pi
def grid(x):
 return np.rint(x/.05).astype(np.int32)+1800
def stencil(t,w):
 return np.stack(np.meshgrid(t,t,np.deg2rad(w)),axis=-1).reshape(-1,3)
stages=[stencil(np.arange(-2,3)*.10,np.arange(-3,4)*1.5),stencil(np.arange(-2,3)*.05,np.arange(-3,4)*.35)]
ang=np.deg2rad(np.arange(-90,90));beam=np.column_stack((np.cos(ang),np.sin(ang)))
maps=[np.zeros((3600,3600),np.uint8) for _ in range(2)]
est=np.zeros_like(odom)
likelihood=np.zeros_like(maps[0])
kernel=np.uint8(255*np.exp(-np.sum(np.mgrid[-5:6,-5:6]**2,axis=0)/(2*1.8**2)))
offset=np.stack(np.mgrid[-5:6,-5:6],axis=-1).reshape(-1,2)
last=-1
count=0
for k,scan in enumerate(r):
 if k:
    inc=rot(-odom[k-1,2])@(odom[k,:2]-odom[k-1,:2])
    est[k,:2]=est[k-1,:2]+rot(est[k-1,2])@inc
    est[k,2]=wrap(est[k-1,2]+odom[k,2]-odom[k-1,2])
 if last>=0 and np.linalg.norm(odom[k,:2]-odom[last,:2])<.12 and abs(wrap(odom[k,2]-odom[last,2]))<.07:continue
 ok=(scan>.1)&(scan<12)
 if ok.sum()<20:continue
 pts=beam[ok]*scan[ok,None]
 if count:
    prior=est[k].copy()
    for st in stages:
        states=est[k]+st
        xy=grid(np.einsum('ijk,nj->kni',rot(states[:,2]),pts[::2])+states[:,None,:2])
        assert xy.min()>=0 and xy.max()<3600
        score=likelihood[xy[:,:,1],xy[:,:,0]].mean(axis=1)/255
        score-=.025*np.sum(((states-prior)/[.12,.12,.055])**2,axis=1)
        est[k]=states[np.argmax(score)]
 for M,pose in zip(maps,[odom[k],est[k]]):
    q=grid(pts@rot(pose[2]).T+pose[:2])
    assert q.min()>5 and q.max()<3595
    M[q[:,1],q[:,0]]=255
 xy=q[:,None,:]+offset
 np.maximum.at(likelihood,(xy[:,:,1],xy[:,:,0]),kernel.ravel())
 last=k;count+=1
np.savetxt(d/'laser_poses.csv',np.c_[ts,odom,est],delimiter=',',header='time,ox,oy,oa,x,y,a')
# Relations only enter after mapping is finished.
ref=np.loadtxt(d/'intel.relations')
dist,idx=cKDTree(ts[:,None]).query(ref[:,:2,None])
valid=dist.max(1)<=.001
idx=idx[valid];ref=ref[valid]
result=dict(scans=len(ts),updates=count,relations=len(ref),total=len(valid),max_dt=float(dist[valid].max()))
plt.rcParams.update({'font.size':8,'pdf.fonttype':42})
fig,ax=plt.subplots(1,2,figsize=(7,2.45),layout='constrained')
for a,M,P,title in zip(ax,maps,[odom,est],['Odometry','Scan to map']):
 p,q=P[idx[:,0]],P[idx[:,1]]
 dp=np.einsum('ijn,nj->ni',rot(-p[:,2]),q[:,:2]-p[:,:2])
 et=np.linalg.norm(dp-ref[:,2:4],axis=1)
 er=np.abs(np.rad2deg(wrap(q[:,2]-p[:,2]-ref[:,7])))
 result[title]={}
 for name,x in [('m',et),('deg',er)]:
    result[title][name]=dict(median=float(np.median(x)),rmse=float(np.sqrt(np.mean(x*x))),p95=float(np.percentile(x,95)))
 y,x=np.nonzero(M);x=(x-1800)*.05;y=(y-1800)*.05
 a.scatter(x,y,s=.22,color='#1a344c',marker='.',linewidths=0,rasterized=True)
 a.plot(*P[:,:2].T,color='#c7511a',alpha=.75,lw=.48)
 a.set(aspect='equal',title=title,xlabel='x (m)',ylabel='y (m)')
 a.grid(alpha=.12)
fig.savefig(d/'laser.pdf',dpi=300)
(d/'laser.json').write_text(json.dumps(result,indent=2))
print(result)
