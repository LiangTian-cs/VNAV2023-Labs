#!/usr/bin/env python3
"""Compare all estimates in cam0 frame; only monocular LDSO receives Sim3 scale."""
from pathlib import Path
import argparse,csv,hashlib,json,re
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
from evo.core.trajectory import PoseTrajectory3D
from evo.core import sync,metrics
from evo.tools import file_interface
import evo
PACKAGE=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--run-dir',type=Path,default=PACKAGE/'results/ldso');p.add_argument('--baseline-dir',type=Path,default=PACKAGE.parent/'results/baseline/evaluation');p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--sensor',type=Path,default=PACKAGE/'config/cam0_sensor.yaml');a=p.parse_args()
run=a.run_dir.resolve();base=a.baseline_dir.resolve()
out=a.output_dir.resolve();out.mkdir(parents=True,exist_ok=False)
# Authoritative T_BS is sensor->body, not its inverse.
sensor=a.sensor.resolve()
text=sensor.read_text();values=re.search(r'data:\s*\[([^]]+)\]',text,re.S).group(1)
T_BC=np.array([float(x) for x in values.split(',')]).reshape(4,4)
assert np.allclose(T_BC[3],[0,0,0,1])
R_BC=Rotation.from_matrix(T_BC[:3,:3]);t_BC=T_BC[:3,3]
metadata={};trajs={}
for name in ('orbslam','kimera','groundtruth'):
    path=base/(name+'.tum');tr=file_interface.read_tum_trajectory_file(str(path))
    q=Rotation.from_quat(tr.orientations_quat_wxyz[:,[1,2,3,0]])
    pos=tr.positions_xyz+q.apply(t_BC)
    qc=(q*R_BC).as_quat()
    trajs[name]=PoseTrajectory3D(positions_xyz=pos,orientations_quat_wxyz=qc[:,[3,0,1,2]],timestamps=tr.timestamps)
    metadata[name]=dict(source=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),poses=len(tr.timestamps),source_frame='body',comparison_frame='cam0',scale_policy='SE3_only_scale_1')
path=run/'results.txt';data=path.read_bytes()
assert not [b for b in data if b<32 and b not in (9,10,13)],'Unexpected control characters in raw LDSO export'
v=np.loadtxt(path);assert v.ndim==2 and v.shape[1]==8 and np.isfinite(v).all()
v=v[np.argsort(v[:,0])];assert np.all(np.diff(v[:,0])>0)
assert 1e9<v[0,0]<2e9,'Expected seconds from ImageFolderReader and printResult'
qnorm=np.linalg.norm(v[:,4:8],axis=1);assert np.all(qnorm>1e-8)
trajs['ldso']=PoseTrajectory3D(positions_xyz=v[:,1:4],orientations_quat_wxyz=(v[:,4:8]/qnorm[:,None])[:,[3,0,1,2]],timestamps=v[:,0])
metadata['ldso']=dict(source=str(path),sha256=hashlib.sha256(data).hexdigest(),poses=len(v),source_frame='cam0',comparison_frame='cam0',quaternion_norm_error_max=float(abs(qnorm-1).max()),scale_policy='Sim3_required_monocular',output_type='optimized keyframes, not all image poses')
start=max(tr.timestamps[0] for tr in trajs.values());end=min(tr.timestamps[-1] for tr in trajs.values())
assert end-start>150,'Insufficient full-sequence temporal coverage'
def window(tr):
    keep=(tr.timestamps>=start)&(tr.timestamps<=end)
    return PoseTrajectory3D(positions_xyz=tr.positions_xyz[keep],orientations_quat_wxyz=tr.orientations_quat_wxyz[keep],timestamps=tr.timestamps[keep])
ref=window(trajs['groundtruth']);results={};aligned={};errors={}
for name in ('orbslam','kimera','ldso'):
    gt,est=sync.associate_trajectories(ref,window(trajs[name]),max_diff=.005)
    assert len(est.timestamps)>100
    R,t,scale=est.align(gt,correct_scale=name=='ldso')
    if name!='ldso':assert abs(scale-1)<1e-12
    ape=metrics.APE(metrics.PoseRelation.translation_part);ape.process_data((gt,est))
    q1=Rotation.from_quat(est.orientations_quat_wxyz[:,[1,2,3,0]])
    q2=Rotation.from_quat(gt.orientations_quat_wxyz[:,[1,2,3,0]])
    angles=np.rad2deg((q2.inv()*q1).magnitude())
    results[name]=dict(associated_poses=len(est.timestamps),ate_m={k:float(v) for k,v in ape.get_all_statistics().items()},rotation_ape_deg=dict(rmse=float(np.sqrt(np.mean(angles**2))),max=float(angles.max())),max_association_difference_s=float(np.max(abs(gt.timestamps-est.timestamps))),alignment=dict(type='Sim3' if name=='ldso' else 'SE3',scale=float(scale),R=R.tolist(),t=t.tolist()),first_output_s=float(trajs[name].timestamps[0]),last_output_s=float(trajs[name].timestamps[-1]),max_output_gap_s=float(np.diff(trajs[name].timestamps).max()))
    aligned[name]=est;errors[name]=(est.timestamps-start,ape.error,angles)
    file_interface.write_tum_trajectory_file(str(out/(name+'_cam0_aligned.tum')),est)
    with (out/(name+'_errors.csv')).open('w') as f:
        w=csv.writer(f);w.writerow(['timestamp_s','gt_timestamp_s','position_error_m','rotation_error_deg']);w.writerows(zip(est.timestamps,gt.timestamps,ape.error,angles))
for name,tr in trajs.items():file_interface.write_tum_trajectory_file(str(out/(name+'_cam0_raw.tum')),tr)
fig,axes=plt.subplots(1,3,figsize=(15,5))
for ax,name in zip(axes,('orbslam','kimera','ldso')):
    tr=window(trajs[name]);ax.plot(tr.positions_xyz[:,0],tr.positions_xyz[:,1],lw=1)
    ax.set_title(name+' raw cam0');ax.set_xlabel('x (arbitrary units)' if name=='ldso' else 'x (m)');ax.set_ylabel('y');ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.3)
fig.tight_layout();fig.savefig(out/'THREE_SYSTEMS_RAW.png',dpi=170);plt.close(fig)
fig,ax=plt.subplots(figsize=(9,7));ax.plot(ref.positions_xyz[:,0],ref.positions_xyz[:,1],color='black',lw=1.6,label='GT cam0')
for name,tr in aligned.items():ax.plot(tr.positions_xyz[:,0],tr.positions_xyz[:,1],lw=.9,label=name+(' Sim3' if name=='ldso' else ' SE3'))
ax.set(xlabel='x (m)',ylabel='y (m)',title='MH_01_easy: aligned in a common cam0 frame');ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.3);ax.legend();fig.tight_layout();fig.savefig(out/'THREE_SYSTEMS_ALIGNED.png',dpi=180);plt.close(fig)
fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True)
for name,(ts,d,angle) in errors.items():axes[0].plot(ts,d,label=name,lw=.8);axes[1].plot(ts,angle,label=name,lw=.8)
axes[0].set_ylabel('Position APE (m)');axes[1].set_ylabel('Orientation APE (deg)');axes[1].set_xlabel('Seconds in common window')
for ax in axes:ax.legend();ax.grid(alpha=.3)
fig.tight_layout();fig.savefig(out/'THREE_SYSTEMS_ERRORS.png',dpi=180);plt.close(fig)
log=(run/'runtime.txt').read_text(errors='replace')
summary=re.search(r'VNAV_INPUT_SUMMARY planned=(\d+) processed=(\d+) last_index=(\d+) dataset_images=(\d+) lost=(\d+) initialized=(\d+)',log)
assert summary,'No auditable input summary'
planned,processed,last,images,lost,initialized=map(int,summary.groups())
runmeta=json.loads((run/'RUN.json').read_text())
full_ok=runmeta.get('returncode')==0 and planned==processed==images and last==images-1 and lost==0 and initialized==1
verification=dict(full_input_processed=full_ok,planned=planned,processed=processed,last_input_index=last,dataset_images=images,lost=bool(lost),initialized=bool(initialized),init_resets=log.count('RESETTING!'),skip_frames=log.count('SKIPFRAME'),returncode=runmeta.get('returncode'),finite_output=True,monotonic_unique_timestamps=True)
meta=dict(scope='NATIVE_FULL_SEQUENCE_COMPARISON_NOT_DOCKER_OR_GUI_ACCEPTANCE',evo_version=evo.__version__,common_window_s=[float(start),float(end)],duration_s=float(end-start),T_BC=T_BC.tolist(),extrinsics_source=str(sensor),frame_policy='Metric world-body poses composed with calibrated T_BC; LDSO exports Twc. Sim3 applied to LDSO camera poses only; no metric lever arm applied in its unscaled coordinates.',metadata=metadata,results=results,verification=verification,limits=['LDSO monocular vs ORB stereo-inertial vs Kimera stereo VIO: unequal sensors, not a controlled algorithm-only ranking','Kimera use_lcd=0 and provided initialization, initial_k=50','Native/keyframe output sampling differs; APE is computed at native associated outputs, not a common equal-rate grid','Independent alignment fits use GT positions; no timestamp-offset tuning; nearest association <=5 ms','Existing baseline body-frame metrics remain unchanged; these new metrics use cam0 frame'])
(out/'EVALUATION.json').write_text(json.dumps(meta,indent=2)+'\n')
(out/'RUN_VERIFICATION.json').write_text(json.dumps(verification,indent=2)+'\n')
print(json.dumps(dict(verification=verification,results=results),indent=2))
assert full_ok,'Run is partial or lost; do not label full-sequence PASS'
