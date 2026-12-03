#!/usr/bin/env python3
"""Run the pinned official LDSO EuRoC pipeline and preserve all attempts."""
import argparse,datetime,hashlib,json,os,subprocess,time
from pathlib import Path
PACKAGE=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--vnav-root',type=Path,default=Path(os.environ.get('VNAV_ROOT','/root/autodl-tmp/vnav2023')));p.add_argument('--vocabulary',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--start',type=int,default=0);p.add_argument('--end',type=int,default=100000);a=p.parse_args()
ROOT=a.vnav_root.resolve();vocab=a.vocabulary.resolve()
run=a.output_dir.resolve();run.mkdir(parents=True,exist_ok=False)
log=run/'runtime.txt'
src=ROOT/'third_party/lab9/ldso/LDSO-code'
(run/'examples').symlink_to(src/'examples',target_is_directory=True)
(run/'vocab').mkdir();(run/'vocab/orbvoc.dbow3').symlink_to(vocab)
(run/'logs').mkdir(exist_ok=True)
dataset=ROOT/'datasets/vnav/MH_01_easy/mav0/cam0'
cmd=[str(src/'bin/run_dso_euroc'),'preset=0','nogui=1','loopclosing=1','mode=1','files='+str(dataset),'output='+str(run/'results.txt'),'start='+str(a.start),'end='+str(a.end)]
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
meta=dict(status='RUNNING',command=cmd,cwd=str(run),source_commit=subprocess.check_output(['git','-C',str(src),'rev-parse','HEAD'],text=True).strip(),binary_sha256=sha(src/'bin/run_dso_euroc'),vocabulary_sha256=sha(vocab),official_vocabulary_git_blob='04c01796f522839d953ad9c0a2aece8a5d5fd5b2',dataset_csv_sha256=sha(dataset/'data.csv'),input_image_entries=sum(1 for x in (dataset/'data.csv').read_text().splitlines() if x and not x.startswith('#')),started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
(run/'RUN.json').write_text(json.dumps(meta,indent=2))
env=os.environ.copy();env['LD_LIBRARY_PATH']=':'.join([str(ROOT/'lab9/prefixes/orbslam/lib'),str(ROOT/'lab9/prefixes/kimera/lib'),str(src/'lib'),str(src/'thirdparty/g2o/lib'),str(src/'thirdparty/DBoW3/build/src')])
t=time.monotonic()
try:
    with log.open('w') as f:r=subprocess.run(cmd,cwd=run,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=1800)
    meta.update(returncode=r.returncode,status='EXITED')
except subprocess.TimeoutExpired:
    meta.update(returncode=None,status='TIMEOUT')
finally:
    meta.update(elapsed_wall_s=time.monotonic()-t,finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    (run/'RUN.json').write_text(json.dumps(meta,indent=2)+'\n')
print(json.dumps(meta,indent=2))
