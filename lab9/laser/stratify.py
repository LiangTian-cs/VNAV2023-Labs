import numpy as np
from pathlib import Path
d=Path(__file__).resolve().parent
data=np.loadtxt(d/'laser_poses.csv',delimiter=',')
ref=np.loadtxt(d/'intel.relations')
t=data[:,0]
print('unique stamps',len(set(t)),len(t),'backsteps',np.sum(np.diff(t)<0))
index={a:i for i,a in enumerate(t)}
ij=np.array([[index[x],index[y]] for x,y in ref[:,:2]])
assert np.array_equal(t[ij],ref[:,:2])
dt=abs(ref[:,1]-ref[:,0])
for k in [1,4]:
 a,b=data[ij[:,0],k:k+3],data[ij[:,1],k:k+3]
 pred=(b[:,0]-a[:,0]+1j*(b[:,1]-a[:,1]))*np.exp(-1j*a[:,2])
 e=abs(pred-(ref[:,2]+1j*ref[:,3]))
 yaw=np.degrees(abs(np.angle(np.exp(1j*(b[:,2]-a[:,2]-ref[:,7])))))
 for mask in [dt<60,dt>=60,dt>=0]:
    print(k,mask.sum(),np.percentile(e[mask],[50,95]),np.sqrt(np.mean(e[mask]**2)),np.sqrt(np.mean(yaw[mask]**2)))
