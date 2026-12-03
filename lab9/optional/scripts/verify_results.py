#!/usr/bin/env python3
"""Verify optional saved evidence without datasets, binaries or server paths."""
from pathlib import Path
import csv,hashlib,json,re
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib.image as mpimg
PACKAGE=Path(__file__).resolve().parents[1]
manifest=json.loads((PACKAGE/'CHECKSUMS.json').read_text())
files={str(p.relative_to(PACKAGE)) for p in PACKAGE.rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.name!='CHECKSUMS.json'}
assert files==set(manifest)
for rel,digest in manifest.items():assert hashlib.sha256((PACKAGE/rel).read_bytes()).hexdigest()==digest,rel
source=json.loads((PACKAGE/'SOURCE_MAP.json').read_text())
for rel,record in source.items():
    if record['packaging_changes'] is False:assert hashlib.sha256((PACKAGE/rel).read_bytes()).hexdigest()==record['source_sha256'],rel
run=PACKAGE/'results/ldso';meta=json.loads((run/'RUN.json').read_text());check=json.loads((run/'VERIFICATION.json').read_text());log=(run/'runtime.txt').read_text()
assert meta['returncode']==0 and check['full_input_processed']
assert check['processed']==check['dataset_images']==3682 and check['last_input_index']==3681
assert not check['lost'] and check['init_resets']==check['skip_frames']==0
assert re.search(r'VNAV_INPUT_SUMMARY planned=3682 processed=3682 last_index=3681 dataset_images=3682 lost=0 initialized=1',log)
raw=np.loadtxt(run/'results.txt');assert raw.shape==(711,8) and np.isfinite(raw).all()
assert np.all(np.diff(np.sort(raw[:,0]))>0)
results={}
for stage in ('001_full','common_samples'):
    folder=PACKAGE/'results/evaluation'/stage;stats=json.loads((folder/'EVALUATION.json').read_text());native=stage=='001_full'
    gt=np.loadtxt(folder/('groundtruth_cam0_raw.tum' if native else 'groundtruth.tum'))
    results[stage]={}
    for name in ('orbslam','kimera','ldso'):
        estimate=np.loadtxt(folder/(name+('_cam0_aligned.tum' if native else '_aligned.tum')))
        if native:
            rows=list(csv.DictReader((folder/(name+'_errors.csv')).open()))
            times=np.array([float(row['gt_timestamp_s']) for row in rows]);errors=np.array([float(row['position_error_m']) for row in rows]);angles=np.array([float(row['rotation_error_deg']) for row in rows])
        else:
            table=np.loadtxt(folder/(name+'_errors.csv'),delimiter=',');times=table[:,0];errors=table[:,1];angles=table[:,2]
        ids=np.searchsorted(gt[:,0],times);assert np.array_equal(gt[ids,0],times)
        assert len(estimate)==len(errors) and np.all(np.diff(estimate[:,0])>0)
        assert np.max(abs(np.linalg.norm(estimate[:,1:4]-gt[ids,1:4],axis=1)-errors))<1e-8
        rot=np.degrees((Rotation.from_quat(gt[ids,4:8]).inv()*Rotation.from_quat(estimate[:,4:8])).magnitude())
        assert np.max(abs(rot-angles))<1e-6
        rmse=float(np.sqrt(np.mean(errors**2)));assert abs(rmse-stats['results'][name]['ate_m']['rmse'])<1e-10
        scale=stats['results'][name]['alignment']['scale'] if native else stats['results'][name]['scale']
        assert scale>0 if name=='ldso' else scale==1
        if not native:assert len(estimate)==stats['accepted_times']==685
        results[stage][name]=dict(poses=len(estimate),rmse_m=rmse,scale=scale)
for name in ('THREE_SYSTEMS_RAW.png','THREE_SYSTEMS_ALIGNED.png','THREE_SYSTEMS_ERRORS.png'):
    image=mpimg.imread(PACKAGE/'results/evaluation/001_full'/name);assert image.size>0 and image.std()>.01
proof=json.loads((PACKAGE/'results/d5/D5_NUMERICAL_CHECK.json').read_text());assert proof['passed'] and proof['trials']==len(proof['checks'])==60
assert proof['max_absolute_disagreement']<1e-10
assert not any(p.suffix.lower() in {'.pdf','.tex','.docx','.bag','.zip','.mp4','.dbow3','.so'} for p in PACKAGE.rglob('*') if p.is_file())
print(json.dumps(dict(passed=True,files=len(files),input_images=3682,ldso_keyframes=711,d5_checks=60,evaluations=results),indent=2))
