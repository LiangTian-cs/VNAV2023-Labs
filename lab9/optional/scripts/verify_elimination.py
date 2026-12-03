#!/usr/bin/env python3
"""Check exact elimination and gauge invariance; not a SLAM convergence test."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if a.output.exists():raise SystemExit('Output exists; choose a new filename')
rng = np.random.default_rng(20261203)
checks = []
for disconnected in (False, True):
    n, m = 5, 4
    odom = [(0,1),(1,2),(3,4)]
    land = [(0,0),(1,0),(2,1),(3,2),(4,2),(4,3)]
    if not disconnected:
        odom.append((2,3))
    edges = [(i,n+k) for i,k in land] + odom
    A = np.zeros((3*len(edges),3*(n+m)))
    for r,(i,j) in enumerate(edges):
        A[3*r:3*r+3,3*i:3*i+3] = -np.eye(3)
        A[3*r:3*r+3,3*j:3*j+3] = np.eye(3)
    P = np.eye(len(A))-A@np.linalg.pinv(A)
    anchors = [0,3] if disconnected else [0]
    keep = [k for k in range(A.shape[1]) if k//3 not in anchors]
    Aa = A[:,keep]
    for trial in range(30):
        R = Rotation.random(n, random_state=rng).as_matrix()
        measurements = rng.normal(size=(len(edges),3))
        b = np.concatenate([R[i]@measurements[r] for r,(i,j) in enumerate(edges)])
        rel = Rotation.random(len(odom), random_state=rng).as_matrix()
        phi = sum(np.linalg.norm(R[j]-R[i]@q)**2 for (i,j),q in zip(odom,rel))
        x = np.linalg.lstsq(A,b,rcond=None)[0]
        xa = np.linalg.lstsq(Aa,b,rcond=None)[0]
        full = np.linalg.norm(A@x-b)**2+phi
        reduced = b@P@b+phi
        anchored = np.linalg.norm(Aa@xa-b)**2+phi
        error = max(abs(full-reduced),abs(full-anchored))
        assert error < 1e-10*max(1.,full)
        checks.append(dict(disconnected=disconnected,trial=trial,full=float(full),reduced=float(reduced),anchored=float(anchored),error=float(error)))
    assert np.linalg.matrix_rank(Aa)==Aa.shape[1]
    assert np.linalg.norm(P@P-P)<1e-11
out = dict(seed=20261203,trials=len(checks),passed=True,max_absolute_disagreement=max(x['error'] for x in checks),checks=checks,numpy=np.__version__)
a.output.write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({k:v for k,v in out.items() if k!='checks'},indent=2))
