"""Acknowledged deterministic ROS input playback on a private master, no actuator interfaces."""
import argparse,collections,csv,hashlib,json,os,signal,socket,subprocess,time,xmlrpc.client
from pathlib import Path
import numpy as np
import rosbag,threading
from race_inputs import Inputs,TBC,ROOT,BAG

HERE=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('--limit',type=int,default=120)
parser.add_argument('--label',default='smoke');args=parser.parse_args()
OUT=Path(__import__('tempfile').mkdtemp(prefix='race-'+args.label+'-',dir=HERE))
os.environ['ROS_LOG_DIR']=str(OUT/'ros_logs')
sock=socket.socket();sock.bind(('127.0.0.1',0));port=sock.getsockname()[1];sock.close()
os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOSTNAME='127.0.0.1')
os.environ.pop('ROS_IP',None)
import rospy
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock

children=[];events={i:[] for i in range(4)};last={};poses=collections.Counter();rels=collections.Counter()
capture=rosbag.Bag(str(OUT/'estimated_outputs.bag'),'w');capture_lock=threading.Lock()
def launch(cmd,log):
    f=log.open('w');p=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    children.append((p,f));return p
def wait_for(test,timeout=60):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        if test():return
        for p,f in children:
            if p.poll() is not None:raise RuntimeError('Owned ROS process exited '+str(p.returncode))
        time.sleep(.005)
    raise TimeoutError('Waiting for ROS processing acknowledgements')
def on_status(m,method):
    d=json.loads(m.data);events[method].append(d);last[method]=d
def on_pose(m,method):
    with capture_lock:capture.write('/office_m'+str(method)+'/estimated_pose',m,m.header.stamp)
    poses[method]+=1
def on_rel(m,method):
    with capture_lock:capture.write('/office_m'+str(method)+'/relative_pose',m,m.header.stamp)
    rels[method]+=1
result={'output':str(OUT),'input_bag':str(BAG),'requested_limit':args.limit,
        'playback':'acknowledged racing RGB/depth messages; GT interpolated at image stamp',
        'T_body_camera':TBC.tolist(),'extrinsic_source':'VNAV2023 ROS1 lab6 starter; not independently calibrated',
        'source_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in HERE.glob('*.py')},
        'success':False}
print('OUTPUT',OUT,flush=True)
try:
    data=Inputs()
    result.update(input_total_messages=data.total_messages,camera=dict(width=data.info.width,height=data.info.height,
        K=list(data.info.K),D=list(data.info.D),distortion_model=data.info.distortion_model),
        tf_edges=sorted(data.tf_edges))
    launch(['roscore','-p',str(port)],OUT/'roscore.log')
    def master_ready():
        try:return xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/office_evaluation')[0]==1
        except Exception:return False
    wait_for(master_ready)
    rospy.set_param('/use_sim_time',True)
    rospy.init_node('office_evaluation',disable_signals=True)
    pubs={name:rospy.Publisher('/office_input/'+name,typ,queue_size=5,latch=name=='camera_info')
          for name,typ in [('rgb',Image),('depth',Image),('ground_truth',Odometry),('camera_info',CameraInfo)]}
    clock=rospy.Publisher('/clock',Clock,queue_size=5,latch=True)
    subs=[]
    for method in range(4):
        dest=OUT/f'method_{method}';dest.mkdir();ns='/office_m'+str(method)
        rospy.set_param(ns+'/method',method);rospy.set_param(ns+'/output_dir',str(dest))
        rospy.set_param(ns+'/T_body_camera',TBC.ravel().tolist());rospy.set_param(ns+'/visualization_gt_scale',True)
        subs.extend([rospy.Subscriber(ns+'/status',String,on_status,callback_args=method,queue_size=50),
                     rospy.Subscriber(ns+'/estimated_pose',PoseStamped,on_pose,callback_args=method,queue_size=50),
                     rospy.Subscriber(ns+'/relative_pose',PoseStamped,on_rel,callback_args=method,queue_size=50)])
        cmd=['roslaunch',str(HERE.parent/'017/lab_6/launch/video_tracking.launch'),'node_name:=office_m'+str(method),
             'pose_estimator:='+str(method),'output_dir:='+str(dest)]
        launch(cmd,dest/'node.log')
    wait_for(lambda:all(p.get_num_connections()==4 for p in pubs.values()))
    pubs['camera_info'].publish(data.info);time.sleep(.3)
    input_csv=(OUT/'input_stamps.csv').open('w');writer=csv.writer(input_csv)
    writer.writerow(['index','stamp_ns','gt_interpolation_bracket_ns']);n=0;started=time.monotonic()
    try:
        for ns,rgb,depth,odom,bracket in data.frames():
            clock.publish(Clock(rospy.Time(ns//10**9,ns%10**9)))
            pubs['rgb'].publish(rgb);pubs['depth'].publish(depth);pubs['ground_truth'].publish(odom)
            wait_for(lambda:all(i in last and last[i]['stamp_ns']==ns for i in range(4)))
            writer.writerow([n,ns,bracket]);input_csv.flush();n+=1
            if n%50==0:print('PROGRESS',n,'seconds',round(time.monotonic()-started,1),flush=True)
            if args.limit and n>=args.limit:break
    finally:input_csv.close()
    if not args.limit:assert n==sum(data.times[0]<=t<=data.times[-1] for t in data.stamps['/tesse/left_cam/rgb/image_raw'])
    time.sleep(.3)
    result.update(processed_frames=n,elapsed_seconds=time.monotonic()-started,
                  full_odom_supported_sequence=not args.limit,methods={})
    for method in range(4):
        rows=list(csv.DictReader((OUT/f'method_{method}/rpe.csv').open()))
        counts=dict(collections.Counter(d['event'] for d in events[method]))
        assert len(events[method])==n and counts.get('INITIALIZED')==1
        assert counts.get('ESTIMATED',0)+counts.get('REJECT_ESTIMATE',0)==n-1
        assert len(rows)==counts.get('ESTIMATED',0)==poses[method]==rels[method]
        stats={}
        for key in ['rotation_chordal','rotation_rad','translation_error','baseline_m','matches','inliers']:
            values=np.array([float(r[key]) for r in rows]);finite=values[np.isfinite(values)]
            stats[key]={'finite':len(finite),'median':float(np.median(finite)) if len(finite) else None,
                        'p95':float(np.percentile(finite,95)) if len(finite) else None,
                        'max':float(np.max(finite)) if len(finite) else None}
        moving=[r for r in rows if float(r['baseline_m'])>=.001]
        vals=np.array([float(r['translation_error']) for r in moving]);vals=vals[np.isfinite(vals)]
        stats['translation_baseline_ge_1mm']=dict(pairs=len(vals),median=float(np.median(vals)) if len(vals) else None,
            p95=float(np.percentile(vals,95)) if len(vals) else None,max=float(np.max(vals)) if len(vals) else None)
        result['methods'][str(method)]=dict(events=counts,estimated_pose_messages=poses[method],relative_pose_messages=rels[method],statistics=stats)
    result['success']=True
except Exception as e:
    result['failure']=repr(e);raise
finally:
    for method in range(4):
        (OUT/f'events_method_{method}.json').write_text(json.dumps(events[method],indent=2)+'\n')
    for p,f in reversed(children):
        for sig,delay in [(signal.SIGINT,5),(signal.SIGTERM,3),(signal.SIGKILL,2)]:
            if p.poll() is not None:break
            os.killpg(p.pid,sig)
            try:p.wait(timeout=delay)
            except subprocess.TimeoutExpired:pass
        f.close()
    rospy.signal_shutdown('Owned office evaluation complete')
    with capture_lock:capture.close()
    (OUT/'SUMMARY.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)
