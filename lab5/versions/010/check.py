from pathlib import Path
import csv, numpy as np
d=Path(__file__).resolve().parent
for k,N in [(0,1583),(1,1385)]:
 root=d/'controls'
 stamps=[r['stamp_ns'] for r in csv.DictReader((root/f'{k}_sift/sift_frames.csv').open())]
 assert len(stamps)==N==len(set(stamps))
 for m in ['SURF','ORB','FAST_BRIEF']:
    rows=list(csv.DictReader((d/f'evidence/{k}_{m}.csv').open()))
    assert [r['stamp_ns'] for r in rows]==stamps
    print(k,m,N,'timestamps match',sum(r['valid']=='0' for r in rows),'invalid')
    assert all(int(r['inliers'])<=int(r['good'])<=int(r['raw']) for r in rows)
 for m in ['sift','lk']:
    path=root/f'{k}_{m}'/('sift_frames.csv' if m=='sift' else 'LK.csv')
    x=np.genfromtxt(path,delimiter=',',skip_header=1)
    print(k,m,len(x),np.mean(x[:,1:],axis=0),np.sum(x[:,-1]==0))
