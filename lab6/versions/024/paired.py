import csv,numpy as np,sys
from pathlib import Path
a,b=map(Path,sys.argv[1:])
for m in range(4):
    paths=[d/f'method_{m}/rpe.csv' for d in (a,b)]
    print(m,'equal files?',paths[0].read_bytes()==paths[1].read_bytes())
    x,y=[{r['stamp_ns']:float(r['translation_error']) for r in csv.DictReader(p.open())} for p in paths]
    idx=sorted(set(x)&set(y))
    if m==3:
        vals=np.array([[x[t],y[t]] for t in idx])
        print('paired Arun',len(idx),np.percentile(vals,[50,95],axis=0),'stereo better',np.sum(vals[:,1]<vals[:,0]))
