#!/usr/bin/env python3
"""Supplement native APE with identical LDSO-keyframe timestamps for all methods."""
from pathlib import Path
import argparse,json
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from evo.core.trajectory import PoseTrajectory3D
from evo.core import metrics
from evo.tools import file_interface
PACKAGE=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--input-dir',type=Path,default=PACKAGE/'results/evaluation/001_full');p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args()
src=a.input_dir.resolve();out=a.output_dir.resolve();out.mkdir(parents=True,exist_ok=False)
meta=json.loads((src/'EVALUATION.json').read_text())
tr={n:file_interface.read_tum_trajectory_file(str(src/(n+'_cam0_raw.tum'))) for n in ('groundtruth','orbslam','kimera','ldso')}
start,end=meta['common_window_s'];times=tr['ldso'].timestamps
mask=(times>=start)&(times<=end)
# No long-gap interpolation; all estimates must bracket every accepted time.
for n in ('groundtruth','orbslam','kimera'):
    tt=tr[n].timestamps;j=np.searchsorted(tt,times,side='right');valid=(j>0)&(j<len(tt));j=np.clip(j,1,len(tt)-1)
    mask &= valid & ((tt[j]-tt[j-1])<=.5)
times=times[mask]
assert len(times)>100
sampled={}
for n,t in tr.items():
    pos=np.stack([np.interp(times,t.timestamps,t.positions_xyz[:,k]) for k in range(3)],axis=1)
    rot=Rotation.from_quat(t.orientations_quat_wxyz[:,[1,2,3,0]])
    q=Slerp(t.timestamps,rot)(times).as_quat()
    sampled[n]=PoseTrajectory3D(positions_xyz=pos,orientations_quat_wxyz=q[:,[3,0,1,2]],timestamps=times)
results={}
for n in ('orbslam','kimera','ldso'):
    est=sampled[n];gt=sampled['groundtruth'];R,t,scale=est.align(gt,correct_scale=n=='ldso')
    metric=metrics.APE(metrics.PoseRelation.translation_part);metric.process_data((gt,est))
    angle=np.rad2deg((Rotation.from_quat(gt.orientations_quat_wxyz[:,[1,2,3,0]]).inv()*Rotation.from_quat(est.orientations_quat_wxyz[:,[1,2,3,0]])).magnitude())
    results[n]=dict(poses=len(times),ate_m={k:float(v) for k,v in metric.get_all_statistics().items()},rotation_rmse_deg=float(np.sqrt(np.mean(angle**2))),scale=float(scale),alignment='Sim3' if n=='ldso' else 'SE3')
    np.savetxt(out/(n+'_errors.csv'),np.c_[times,metric.error,angle],delimiter=',',header='timestamp_s,position_error_m,rotation_error_deg')
    file_interface.write_tum_trajectory_file(str(out/(n+'_aligned.tum')),est)
file_interface.write_tum_trajectory_file(str(out/'groundtruth.tum'),sampled['groundtruth'])
result=dict(policy='Same observed LDSO keyframe timestamps; linear position interpolation and quaternion SLERP for GT/ORB/Kimera; maximum bracketing gap 0.5 s. Each alignment refitted on identical timestamps. Not a uniform-time evaluation or claim of all-frame pose accuracy.',accepted_times=len(times),native_ldso_common_times=int(((tr['ldso'].timestamps>=start)&(tr['ldso'].timestamps<=end)).sum()),common_window_s=[start,end],results=results)
(out/'EVALUATION.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
