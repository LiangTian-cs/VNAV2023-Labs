import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np,rosbag,rospy
from scipy.spatial.transform import Rotation
from office_inputs import Inputs,TBC,ROOT
HERE=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('--expected-frames',type=int,default=3890);a=p.parse_args();OUT=a.output
s=json.loads((OUT/'SUMMARY.json').read_text());assert s['success'] and s['processed_frames']==a.expected_frames
if a.expected_frames==3890:assert s['full_sequence']
lock=json.loads((HERE/'MODEL_LOCK.json').read_text());assert hashlib.sha256((HERE/'robust_pose.py').read_bytes()).hexdigest()==lock['robust_pose_sha256']
reference=ROOT/'lab6/results/office-shared013-full-36y8tynz'
inputs=list(csv.DictReader((OUT/'input_stamps.csv').open()));stamps=[int(r['stamp_ns']) for r in inputs]
old_stamps=[int(r['stamp_ns']) for r in csv.DictReader((reference/'input_stamps.csv').open())]
assert stamps==old_stamps[:a.expected_frames]
hashes={r['stamp_ns']:r for r in map(json.loads,(OUT/'backend/input_hashes.jsonl').read_text().splitlines())}
assert sorted(hashes)==stamps[1:]
def matrix(m):
    p=m.pose.position;q=m.pose.orientation;T=np.eye(4);T[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();T[:3,3]=[p.x,p.y,p.z];return T
relative={};world={}
with rosbag.Bag(str(OUT/'ros_evidence.bag')) as bag:
    for topic,m,t in bag.read_messages():
        if topic.endswith('/relative_pose'):relative[m.header.stamp.to_nsec()]=matrix(m)
        if topic.endswith('/estimated_pose'):world[m.header.stamp.to_nsec()]=matrix(m)
assert sorted(relative)==sorted(world)==stamps[1:]
maxima=dict(initializer_matrix=0.,reference_relative_matrix=0.,reference_world_matrix=0.,independent_translation_error=0.,independent_world_matrix=0.)
matched=0;last=stamps[-1]+1
with rosbag.Bag(str(reference/'ros_evidence.bag')) as bag:
    for topic,m,t in bag.read_messages(topics=['/shared_frontend/packet','/lab6_013/hybrid/relative_pose','/lab6_013/hybrid/estimated_pose'],end_time=rospy.Time(last//10**9,last%10**9)):
        if topic=='/shared_frontend/packet':
            d=json.loads(m.data);ns=d['stamp_ns']
            if d['initialize']:continue
            h=hashes[ns];rays=np.array(d['rays'],dtype='<f8');K=np.array(d['K'],dtype='<f8').reshape(3,3)
            assert hashlib.sha256(rays.tobytes()).hexdigest()==h['rays_sha256'],'Changed bearings at '+str(ns)
            assert hashlib.sha256(K.tobytes()).hexdigest()==h['K_sha256'] and h['seed']==d['seed'] and h['previous_stamp_ns']==d['previous_stamp_ns']
            for method in [0,1]:maxima['initializer_matrix']=max(maxima['initializer_matrix'],float(np.max(abs(np.array(d['legacy'][method]).reshape(3,4)-np.array(h['initials'][str(method)])))))
            matched+=1
        elif topic.endswith('/relative_pose'):
            ns=m.header.stamp.to_nsec();maxima['reference_relative_matrix']=max(maxima['reference_relative_matrix'],float(np.max(abs(matrix(m)-relative[ns]))))
        else:
            ns=m.header.stamp.to_nsec();maxima['reference_world_matrix']=max(maxima['reference_world_matrix'],float(np.max(abs(matrix(m)-world[ns]))))
assert matched==a.expected_frames-1
data=Inputs();wc={}
for ns in stamps:
    m,_=data.odom_at(ns);q=m.pose.pose.orientation;p=m.pose.pose.position;T=np.eye(4)
    T[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();T[:3,3]=[p.x,p.y,p.z];wc[ns]=T@TBC
prev=dict(zip(stamps[1:],stamps[:-1]));rows=list(csv.DictReader((OUT/'backend/metrics.csv').open()))
assert len(rows)==a.expected_frames-1
for row in rows:
    ns=int(row['stamp_ns']);truth=np.linalg.inv(wc[prev[ns]])@wc[ns];T=relative[ns];baseline=np.linalg.norm(truth[:3,3])
    actual=np.linalg.norm(truth[:3,3]/baseline-T[:3,3]/np.linalg.norm(T[:3,3]))
    maxima['independent_translation_error']=max(maxima['independent_translation_error'],abs(actual-float(row['translation_error'])))
    display=T.copy();display[:3,3]*=baseline/np.linalg.norm(display[:3,3]);maxima['independent_world_matrix']=max(maxima['independent_world_matrix'],float(np.max(abs(wc[prev[ns]]@display-world[ns]))))
assert all(x<1e-7 for x in maxima.values()),maxima
profiles=list(hashes.values());profile_summary={}
for key in ['sift_s','match_s','legacy_s','frontend_s']:
    x=np.array([h['profile'][key] for h in profiles]);profile_summary[key]=dict(median_ms=float(np.median(x)*1000),p95_ms=float(np.percentile(x,95)*1000))
report=dict(pass_checks=True,frames=a.expected_frames,pairs=matched,locked_estimator_unchanged=True,
            exact_bearing_hashes_match013=True,stamps_no_drops_reordering=True,max_absolute_difference=maxima,
            measured_frames_per_second=s['frames_per_second'],frontend_profile=profile_summary,
            nonconverged=sum(r['converged']!='True' for r in rows),latency_seconds=s['latency_seconds'],send_lateness_seconds=s['send_lateness_seconds'])
(OUT/'INDEPENDENT_VERIFICATION.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
