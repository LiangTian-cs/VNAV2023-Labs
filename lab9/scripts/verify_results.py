"""Verify packaged baseline evidence without the server dataset, binaries or absolute paths."""
from pathlib import Path
from decimal import Decimal
import csv,hashlib,json
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib.image as mpimg
PACKAGE=Path(__file__).resolve().parents[1];BASE=PACKAGE/'results/baseline';EVAL=BASE/'evaluation'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
manifest=json.loads((PACKAGE/'SHA256_MANIFEST.json').read_text())
files={str(p.relative_to(PACKAGE)) for p in PACKAGE.rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.name!='SHA256_MANIFEST.json'}
assert files==set(manifest),'Manifest/file list mismatch'
for rel,digest in manifest.items():assert sha(PACKAGE/rel)==digest,rel
source_map=json.loads((PACKAGE/'SOURCE_MAP.json').read_text())
for rel,record in source_map.items():
 if record['packaging_changes'] is False:assert sha(PACKAGE/rel)==record['source_sha256'],rel
run=json.loads((BASE/'RUN.json').read_text());meta=json.loads((EVAL/'EVALUATION.json').read_text());original=json.loads((BASE/'VERIFICATION.json').read_text())
assert run['returncodes']=={'orbslam':0,'kimera':0}
assert not original['docker_completed'] and not original['optional_ldso_completed']
assert 'NATIVE_FULL_SEQUENCE' in meta['scope']
gt=np.loadtxt(EVAL/'groundtruth.tum');assert len(gt)==36382
report=dict(success=False,manifest_files=len(files),methods={},scope='saved native full-sequence evidence, not Docker or LDSO acceptance')
for name,expected in [('orbslam',3609),('kimera',809)]:
 rows=list(csv.DictReader((EVAL/f'{name}_errors.csv').open()));aligned=np.loadtxt(EVAL/f'{name}_aligned.tum')
 assert len(rows)==len(aligned)==expected==meta['results'][name]['associated_poses']
 ts=np.array([float(r['timestamp_s']) for r in rows]);refs=np.array([float(r['reference_timestamp_s']) for r in rows]);error=np.array([float(r['position_error_m']) for r in rows]);angle=np.array([float(r['rotation_error_deg']) for r in rows])
 assert np.array_equal(ts,aligned[:,0]) and np.all(np.diff(ts)>0)
 indices=np.searchsorted(gt[:,0],refs);assert np.array_equal(gt[indices,0],refs)
 measured=np.linalg.norm(aligned[:,1:4]-gt[indices,1:4],axis=1);assert np.max(abs(measured-error))<1e-8
 observed=np.degrees((Rotation.from_quat(gt[indices,4:8]).inv()*Rotation.from_quat(aligned[:,4:8])).magnitude());assert np.max(abs(observed-angle))<1e-6
 rmse=float(np.sqrt(np.mean(error**2)));assert abs(rmse-meta['results'][name]['ate_m']['rmse'])<1e-10
 assert np.max(abs(ts-refs))<=.005
 R=np.array(meta['results'][name]['alignment']['R']);assert np.linalg.norm(R.T@R-np.eye(3))<1e-10 and abs(np.linalg.det(R)-1)<1e-10
 assert meta['results'][name]['alignment']['scale']==1
 report['methods'][name]=dict(samples=expected,position_rmse=rmse,max_position_reconstruction_disagreement=float(np.max(abs(measured-error))))
raw=[l.split() for l in (BASE/'orbslam/CameraTrajectory.txt').read_text().splitlines() if l.strip() and not l.startswith('#')]
tum=[l.split() for l in (EVAL/'orbslam.tum').read_text().splitlines() if l.strip() and not l.startswith('#')]
assert len(raw)==len(tum)==3678
for a,b in zip(raw,tum):assert abs(Decimal(a[0])/Decimal(10**9)-Decimal(b[0]))<=Decimal('1e-9')
camera=[int(t) for t in (BASE/'input_camera_timestamps_ns.txt').read_text().splitlines()];assert len(camera)==3682 and all(a<b for a,b in zip(camera,camera[1:]))
assert abs(meta['metadata']['orbslam']['last_s']-camera[-1]*1e-9)<1e-6
assert 0<=camera[-1]*1e-9-meta['metadata']['kimera']['last_s']<.3
assert meta['metadata']['kimera']['poses']==815 and meta['metadata']['kimera']['quaternion_warning']
assert 'Pipeline successful? Yes!' in (BASE/'kimera/runtime.txt').read_text()
assert 'End of saving trajectory to CameraTrajectory.txt' in (BASE/'orbslam/runtime.txt').read_text()
for name in ['TRAJECTORIES_RAW.png','TRAJECTORIES_ALIGNED.png','ERRORS_ALIGNED.png']:
 image=mpimg.imread(EVAL/name);assert image.size>0 and image.std()>.01
assert not any(p.suffix.lower() in {'.pdf','.tex','.docx','.bag','.zip','.mp4'} or p.name.lower()=='report.md' for p in PACKAGE.rglob('*') if p.is_file())
report.update(success=True,orb_raw_poses=len(raw),kimera_keyframes=815,camera_pairs=len(camera),alignment='SE3 scale1')
print(json.dumps(report,indent=2))
