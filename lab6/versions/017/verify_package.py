"""Verify the launch-driven package against the immutable full008 ROS evidence."""
import csv,json,hashlib,sys
from pathlib import Path
import numpy as np,rosbag,rospy
from scipy.spatial.transform import Rotation
from office_inputs import ROOT
HERE=Path(__file__).resolve().parent;out=Path(sys.argv[1]);ref=ROOT/'lab6/results/office-full-hu_8dj0r'
s=json.loads((out/'SUMMARY.json').read_text());assert s['success']
stamps=[int(r['stamp_ns']) for r in csv.DictReader((out/'input_stamps.csv').open())]
old=[int(r['stamp_ns']) for r in csv.DictReader((ref/'input_stamps.csv').open())]
assert len(stamps)==s['processed_frames'] and stamps==old[:len(stamps)]
for name in ['solver.hpp','eightpoint_refit.hpp','refine_matches.hpp']:
    assert (HERE/'lab_6/include'/name).read_bytes()==(ROOT/'lab6/versions/008'/name).read_bytes()
max_csv=0.
for method in range(4):
    rows=list(csv.DictReader((out/f'method_{method}/rpe.csv').open()))
    reference=list(csv.DictReader((ref/f'method_{method}/rpe.csv').open()))[:len(stamps)-1]
    assert len(rows)==len(stamps)-1 and [int(r['stamp_ns']) for r in rows]==stamps[1:]
    for a,b in zip(rows,reference):
        for key in a:
            x,y=float(a[key]),float(b[key]);assert np.isnan(x)==np.isnan(y)
            if np.isfinite(x):max_csv=max(max_csv,abs(x-y))
    events=json.loads((out/f'events_method_{method}.json').read_text())
    assert len(events)==len(stamps) and events[0]['event']=='INITIALIZED'
    assert all(e['event']=='ESTIMATED' for e in events[1:])
def matrix(m):
    p=m.pose.position;q=m.pose.orientation;t=np.eye(4)
    t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();t[:3,3]=[p.x,p.y,p.z];return t
new={};max_pose=0.;matched=0;last=stamps[-1]+1
with rosbag.Bag(str(out/'estimated_outputs.bag')) as bag:
    for topic,m,t in bag.read_messages():
        k=(topic,m.header.stamp.to_nsec());assert k not in new;new[k]=matrix(m)
assert len(new)==8*(len(stamps)-1)
with rosbag.Bag(str(ref/'estimated_outputs.bag')) as bag:
    for topic,m,t in bag.read_messages(end_time=rospy.Time(last//10**9,last%10**9)):
        k=(topic,m.header.stamp.to_nsec());assert k in new
        max_pose=max(max_pose,float(np.max(abs(matrix(m)-new[k]))));matched+=1
assert matched==len(new) and max_csv<1e-7 and max_pose<1e-7
r=dict(pass_checks=True,frames=len(stamps),methods=4,actual_ros_messages_checked=matched,
       no_drops_or_rejections=True,max_csv_difference=max_csv,max_pose_matrix_difference=max_pose,
       algorithm_headers_identical_to008=True,scope='launch-driven prefix; existing full008 evidence is reused, not a claim of full017 replay')
(out/'PACKAGE_VERIFICATION.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
