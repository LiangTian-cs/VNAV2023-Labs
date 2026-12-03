"""Full existing Lab9 binaries, isolated outputs; no build/install/ROS/Unity."""
from pathlib import Path
import os,json,subprocess,time,hashlib,signal,argparse
ROOT=Path(os.environ.get('VNAV_ROOT','/root/autodl-tmp/vnav2023')).resolve()
PACKAGE=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True,help='New empty run directory; never overwrite saved evidence');args=p.parse_args()
HERE=args.output.resolve();HERE.mkdir(parents=True,exist_ok=False)
orb=ROOT/'third_party/lab9/orbslam/ORB_SLAM3';params=PACKAGE/'config/kimera'
commands={
 'orbslam':[str(orb/'Examples/Stereo-Inertial/stereo_inertial_euroc'),str(ROOT/'lab9/assets/vocabulary/ORBvoc.txt'),str(PACKAGE/'config/orbslam/EuRoC.yaml'),str(ROOT/'datasets/vnav/MH_01_easy'),str(PACKAGE/'config/orbslam/MH01.txt')],
 'kimera':[str(ROOT/'lab9/build/kimera/Kimera-VIO/stereoVIOEuroc'),'--dataset_type=0','--dataset_path='+str(ROOT/'lab9/compat/kimera-dataset-v1'),'--initial_k=50','--final_k=10000','--params_folder_path='+str(params),'--use_lcd=0','--vocabulary_path='+str(ROOT/'lab9/assets/vocabulary/ORBvoc.yml')]+['--flagfile='+str(params/'flags'/name) for name in ('stereoVIOEuroc.flags','Mesher.flags','VioBackend.flags','RegularVioBackend.flags','Visualizer3D.flags')]+['--logtostderr=1','--colorlogtostderr=0','--log_prefix=1','--v=0','--vmodule=Pipeline*=00','--log_output=1','--log_euroc_gt_data=1','--save_frontend_images=0','--visualize_frontend_images=0','--visualize=false','--visualize_point_cloud=false','--viz_type=2']}
manifest=dict(scope='NATIVE_ISOLATED_NOT_DOCKER; MH01 mirror provenance retained in lab9/dataset-manifest.txt',commands=commands,started_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()),source_lock=(PACKAGE/'provenance/source-lock.txt').read_text(),executables={k:hashlib.sha256(Path(v[0]).read_bytes()).hexdigest() for k,v in commands.items()})
assert not (HERE/'RUN.json').exists(),'Existing run must not be overwritten'
processes={};handles={};start=time.monotonic()
try:
 for name,command in commands.items():
  out=HERE/name;out.mkdir(exist_ok=False)
  if name=='kimera':command.append('--output_path='+str(out)+'/')
  env=os.environ.copy()
  for key in list(env):
   if key.startswith(('ROS_','AMENT_','COLCON_')) or key in ('PYTHONPATH','DISPLAY','WAYLAND_DISPLAY','LD_PRELOAD','CPATH','CPLUS_INCLUDE_PATH','LIBRARY_PATH'):env.pop(key,None)
  prefix=ROOT/'lab9/prefixes'/name
  env.update(PATH='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin',LD_LIBRARY_PATH=str(prefix/'lib')+':'+str(prefix/'lib64'),TMPDIR=str(ROOT/'lab9/tmp'),OMP_NUM_THREADS='4',OPENBLAS_NUM_THREADS='1')
  handles[name]=(out/'runtime.log').open('w')
  p=subprocess.Popen(command,cwd=out,env=env,stdout=handles[name],stderr=subprocess.STDOUT,start_new_session=True);processes[name]=p
  print('START',name,'pid',p.pid,flush=True)
 manifest['pids']={k:p.pid for k,p in processes.items()};(HERE/'RUN.json').write_text(json.dumps(manifest,indent=2))
 while any(p.poll() is None for p in processes.values()):
  if time.monotonic()-start>1200:raise TimeoutError('20-minute safety bound reached')
  print('PROGRESS elapsed_s',round(time.monotonic()-start),'status',{k:p.poll() for k,p in processes.items()},flush=True);time.sleep(30)
 manifest['returncodes']={k:p.returncode for k,p in processes.items()};manifest['wall_s']=time.monotonic()-start
 (HERE/'RUN.json').write_text(json.dumps(manifest,indent=2));print('COMPLETE',manifest['returncodes'],flush=True)
finally:
 for name,p in processes.items():
  if p.poll() is None:
   os.killpg(p.pid,signal.SIGTERM)
   try:p.wait(10)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  handles[name].close()
