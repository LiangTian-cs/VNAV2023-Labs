"""Explicit EuRoC ns/body-state and ORB ns/xyzw to TUM seconds conversion."""
from decimal import Decimal
from pathlib import Path
import csv,hashlib
import numpy as np
from evo.core.trajectory import PoseTrajectory3D
def load(path,kind,out):
    path=Path(path)
    with path.open() as f:
        if kind=='orbslam':rows=[line.split() for line in f if line.strip() and not line.startswith('#')]
        else:rows=[r for r in csv.reader(f) if r and not r[0].startswith('#')]
    assert len(rows)>10,(path,'Too few poses')
    ns=[Decimal(r[0]) for r in rows];assert all(Decimal('1e17')<t<Decimal('1e20') for t in ns)
    seconds=np.array([float(t/Decimal(10**9)) for t in ns]);assert np.all(np.diff(seconds)>0),'Nonmonotonic timestamps'
    values=np.array([r[1:8] for r in rows],float);assert np.isfinite(values).all()
    xyz=values[:,:3];q=values[:,[6,3,4,5]] if kind=='orbslam' else values[:,3:7]
    norm=np.linalg.norm(q,axis=1);assert np.all(norm>1e-12),'Zero quaternion';q=q/norm[:,None]
    target=out/(kind+'.tum')
    with target.open('w') as f:
        for t,p,quat in zip(ns,xyz,q):f.write(f'{t/Decimal(10**9):.9f} '+ ' '.join(f'{x:.12g}' for x in [*p,*quat[1:],quat[0]])+'\n')
    traj=PoseTrajectory3D(positions_xyz=xyz,orientations_quat_wxyz=q,timestamps=seconds)
    meta=dict(source=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),poses=len(rows),first_s=float(seconds[0]),last_s=float(seconds[-1]),duration_s=float(seconds[-1]-seconds[0]),max_gap_s=float(np.diff(seconds).max()),source_timestamp_unit='ns',tum_timestamp_unit='s',quaternion_norm_error_max=float(abs(norm-1).max()),quaternion_normalized=True,quaternion_warning=bool(np.max(abs(norm-1))>1e-3),output=str(target))
    return traj,meta
def window(traj,start,end):
    mask=(traj.timestamps>=start)&(traj.timestamps<=end)
    return PoseTrajectory3D(positions_xyz=traj.positions_xyz[mask],orientations_quat_wxyz=traj.orientations_quat_wxyz[mask],timestamps=traj.timestamps[mask])
