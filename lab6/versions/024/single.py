import ctypes as c, numpy as np, rosbag,json,csv
from pathlib import Path
d=Path(__file__).resolve().parent
fun=c.CDLL(str(d/'single.so')).estimate
fun.argtypes=[c.c_void_p,c.c_void_p]
rng=np.random.default_rng(20261027)
def errors(T,G):
    if T is None:return [None,None]
    T=np.array(T).reshape(3,4)
    a,b=T[:,3],G[:,3]
    return [np.linalg.norm(T[:,:3]-G[:,:3]), np.linalg.norm(a/np.linalg.norm(a)-b/np.linalg.norm(b)) if np.linalg.norm(b)>=.001 and np.linalg.norm(a)>1e-10 else None]
with rosbag.Bag('/root/autodl-tmp/vnav2023/lab6/results/office-shared013-full-36y8tynz/ros_evidence.bag') as bag,(d/'single.csv').open('w') as out:
 w=csv.writer(out)
 w.writerow(['stamp','baseline','one_R','one_t','robust_R','robust_t','draw'])
 for _,msg,_ in bag.read_messages(topics=['/shared_frontend/packet']):
    data=json.loads(msg.data)
    if data['initialize']:continue
    rays=np.array(data['rays'],float).reshape(-1,6)
    idx=rng.choice(len(rays),8,replace=False) if len(rays)>=8 else []
    sample=np.ascontiguousarray(rays[idx])
    T=np.empty((3,4))
    valid=len(idx)==8 and fun(sample.ctypes.data,T.ctypes.data)
    G=np.array(data['truth_relative']).reshape(3,4)
    w.writerow([data['stamp_ns'],np.linalg.norm(G[:,3]),*errors(T if valid else None,G),*errors(data['legacy'][0],G),' '.join(map(str,idx))])
a=np.genfromtxt(d/'single.csv',delimiter=',',skip_header=1,usecols=(1,2,3,4,5))
print('rows',len(a),'counts',np.isfinite(a).sum(0))
for i in [1,2]:
 mask=np.isfinite(a[:,i])&np.isfinite(a[:,i+2])
 print('common',mask.sum(),'median / p90',np.percentile(a[mask][:,[i,i+2]],[50,90],axis=0))
for m in range(4):
 x=np.genfromtxt(f'lab6/evidence/office_four_methods/method_{m}/rpe.csv',delimiter=',',names=True)
 print(m,len(x),np.percentile(x['rotation_chordal'],[50,90]),np.percentile(x['translation_error'][(x['baseline_m']>=.001)|(m==3)],[50,90]),np.median(x['rotation_rad'])*180/np.pi)
