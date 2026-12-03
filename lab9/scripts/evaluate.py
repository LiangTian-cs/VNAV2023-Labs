"""SE3-only alignment on common time support; no scale fitting or GT feedback."""
from pathlib import Path
import json,tempfile,copy,csv,argparse,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
import evo
from evo.core import sync,metrics
from evo.tools import file_interface
from trajectory_io import load,window
PACKAGE=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run-dir',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--groundtruth',type=Path,default=PACKAGE/'results/baseline/evaluation/groundtruth.tum',help='EuRoC ns CSV or exported TUM seconds reference');args=p.parse_args()
HERE=args.run_dir.resolve()
run=json.loads((HERE/'RUN.json').read_text());assert run.get('returncodes')=={'orbslam':0,'kimera':0},'Both full runs must finish successfully'
out=args.output_dir.resolve();out.mkdir(parents=True,exist_ok=False);sources={
 'orbslam':HERE/'orbslam/CameraTrajectory.txt','kimera':HERE/'kimera/traj_vio.csv',
 'groundtruth':args.groundtruth.resolve()}
trajs={};metadata={}
for name,path in sources.items():
    if name=='groundtruth' and path.suffix=='.tum':
        tr=file_interface.read_tum_trajectory_file(str(path));trajs[name]=tr
        metadata[name]=dict(source=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),poses=len(tr.timestamps),source_timestamp_unit='s',tum_timestamp_unit='s',output=str(out/'groundtruth.tum'),note='Already-converted bundled evaluation reference; original raw-source metadata retained in baseline/EVALUATION.json')
        file_interface.write_tum_trajectory_file(str(out/'groundtruth.tum'),tr)
    else:trajs[name],metadata[name]=load(path,name,out)
start=max(t.timestamps[0] for t in trajs.values());end=min(t.timestamps[-1] for t in trajs.values());assert end-start>150
ref=window(trajs['groundtruth'],start,end);results={};aligned={};errors={}
for name in ('orbslam','kimera'):
    gt,est=sync.associate_trajectories(ref,window(trajs[name],start,end),max_diff=.005)
    assert len(est.timestamps)>100
    raw=copy.deepcopy(est);R,t,scale=est.align(gt,correct_scale=False);assert abs(scale-1)<1e-12
    delta=est.positions_xyz-gt.positions_xyz;distance=np.linalg.norm(delta,axis=1)
    q1=est.orientations_quat_wxyz[:,[1,2,3,0]];q2=gt.orientations_quat_wxyz[:,[1,2,3,0]]
    angle=np.rad2deg((Rotation.from_quat(q2).inv()*Rotation.from_quat(q1)).magnitude())
    ape=metrics.APE(metrics.PoseRelation.translation_part);ape.process_data((gt,est));assert np.allclose(distance,ape.error,atol=1e-9)
    results[name]=dict(associated_poses=len(est.timestamps),association_max_diff_s=.005,actual_association_max_diff_s=float(np.max(abs(gt.timestamps-est.timestamps))),ate_m={k:float(v) for k,v in ape.get_all_statistics().items()},rotation_ape_deg=dict(rmse=float(np.sqrt(np.mean(angle**2))),max=float(angle.max())),alignment=dict(type='SE3',scale=float(scale),R=R.tolist(),t=t.tolist()))
    aligned[name]=est;errors[name]=(est.timestamps-start,distance,angle)
    file_interface.write_tum_trajectory_file(str(out/(name+'_aligned.tum')),est)
    with (out/(name+'_errors.csv')).open('w') as f:
        w=csv.writer(f);w.writerow(['timestamp_s','reference_timestamp_s','position_error_m','rotation_error_deg'])
        w.writerows(zip(est.timestamps,gt.timestamps,distance,angle))
for stage in ('raw','aligned'):
    fig,ax=plt.subplots(figsize=(9,7));ax.plot(ref.positions_xyz[:,0],ref.positions_xyz[:,1],color='black',lw=1,label='Ground truth')
    for name in ('orbslam','kimera'):
        tr=window(trajs[name],start,end) if stage=='raw' else aligned[name]
        ax.plot(tr.positions_xyz[:,0],tr.positions_xyz[:,1],lw=1,label=name)
    ax.set(xlabel='x (m)',ylabel='y (m)',title='MH01 '+stage+' / native isolated run');ax.set_aspect('equal',adjustable='datalim');ax.legend();ax.grid(alpha=.3);fig.tight_layout();fig.savefig(out/('TRAJECTORIES_'+stage.upper()+'.png'),dpi=160);plt.close(fig)
fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True)
for name,(ts,d,a) in errors.items():axes[0].plot(ts,d,label=name);axes[1].plot(ts,a,label=name)
axes[0].set_ylabel('Aligned position error (m)');axes[1].set_ylabel('Aligned orientation error (deg)');axes[1].set_xlabel('Time in common window (s)')
for ax in axes:ax.legend();ax.grid(alpha=.3)
fig.tight_layout();fig.savefig(out/'ERRORS_ALIGNED.png',dpi=160);plt.close(fig)
meta=dict(scope='NATIVE_FULL_SEQUENCE_NOT_DOCKER_ACCEPTANCE',evo_version=evo.__version__,metadata=metadata,common_window_s=[float(start),float(end)],results=results,body_frames='ORB inertial SaveTrajectoryEuRoC emits Twb; Kimera logs W_State_Blkf_.pose_; EuRoC GT is body frame',limits=['Kimera use_lcd=0: VIO, not loop-closing SLAM','Kimera starts initial_k=50 using existing provided initialization settings','Ground truth association nearest within5ms, no time offset optimization','SE3 alignment fitted independently, no scale correction; different output/keyframe rates','Docker rubric item not completed; LDSO optional not attempted'])
(out/'EVALUATION.json').write_text(json.dumps(meta,indent=2));print('EVALUATION='+str(out));print(json.dumps(results,indent=2))
