import argparse,collections,csv,hashlib,json,os,signal,socket,subprocess,sys,tempfile,threading,time,xmlrpc.client
from pathlib import Path
import numpy as np,rosbag
from office_inputs import Inputs,TBC,ROOT,BAG
HERE=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('--limit',type=int,default=120);p.add_argument('--label',default='smoke')
p.add_argument('--workers',type=int,default=4);p.add_argument('--window',type=int,default=0);p.add_argument('--rate',type=float,default=0)
p.add_argument('--demo',action='store_true')
args=p.parse_args();window=args.window or 2*args.workers
assert args.workers>0 and window>0 and args.rate>=0
OUT=Path(tempfile.mkdtemp(prefix='office-demo019-'+args.label+'-',dir=ROOT/'lab6/results'))
(OUT/'frontend').mkdir();(OUT/'backend').mkdir()
sock=socket.socket();sock.bind(('127.0.0.1',0));port=sock.getsockname()[1];sock.close()
os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOSTNAME='127.0.0.1',ROS_LOG_DIR=str(OUT/'ros_logs'));os.environ.pop('ROS_IP',None)
import rospy
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
children=[];statuses=[];errors=[];relative=[];poses=[];pose_wall={}
capture=rosbag.Bag(str(OUT/'ros_evidence.bag'),'w');lock=threading.Lock()
def record(topic,m,stamp):
    with lock:capture.write(topic,m,stamp)
def status(m):
    d=json.loads(m.data);ns=int(d['stamp_ns']);d['received_wall']=time.monotonic()
    record('/lab6_fast/status',m,rospy.Time(ns//10**9,ns%10**9));statuses.append(d)
    if d['event']=='ERROR':errors.append(d)
def rel(m):relative.append(m.header.stamp.to_nsec());record('/lab6_fast/relative_pose',m,m.header.stamp)
def pose(m):
    ns=m.header.stamp.to_nsec();poses.append(ns);pose_wall[ns]=time.monotonic();record('/lab6_fast/estimated_pose',m,m.header.stamp)
def clock_callback(m):record('/clock',m,m.clock)
def launch(cmd,log):
    f=log.open('w');proc=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append((proc,f));return proc
def stop():
    for proc,f in reversed(children):
        for sig,delay in [(signal.SIGINT,10),(signal.SIGTERM,3),(signal.SIGKILL,2)]:
            if proc.poll() is not None:break
            os.killpg(proc.pid,sig)
            try:proc.wait(timeout=delay)
            except subprocess.TimeoutExpired:pass
        f.close()
def wait(test,timeout=90):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        if errors:raise RuntimeError(str(errors[-1]))
        if test():return
        for proc,f in children:
            if proc.poll() is not None:raise RuntimeError('Owned process exited '+str(proc.returncode))
        time.sleep(.001)
    raise TimeoutError('Fast pipeline timed out')
report=dict(output=str(OUT),success=False,input_bag=str(BAG),workers=args.workers,window=window,rate=args.rate,requested_limit=args.limit,
    source_sha256={str(p.relative_to(HERE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in HERE.rglob('*') if p.is_file() and 'build' not in p.parts and '__pycache__' not in p.parts})
print('OUTPUT',OUT,flush=True);sent=[];sent_wall={};lateness={};startup_start=time.monotonic()
try:
    data=Inputs();launch(['roscore','-p',str(port)],OUT/'roscore.log')
    if args.demo:
        step=max(1,len(data.positions)//800)
        context=dict(ROS_MASTER_URI=os.environ['ROS_MASTER_URI'],TBC=TBC.tolist(),route=data.positions[::step].tolist())
        (OUT/'DEMO_CONTEXT.json').write_text(json.dumps(context)+'\n')
    def ready():
        try:return xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/fast_eval')[0]==1
        except Exception:return False
    wait(ready);rospy.set_param('/use_sim_time',True);rospy.init_node('fast_evaluation',disable_signals=True)
    pubs={k:rospy.Publisher('/office_input/'+k,t,queue_size=32,latch=k=='camera_info',tcp_nodelay=True) for k,t in
          [('rgb',Image),('depth',Image),('ground_truth',Odometry),('camera_info',CameraInfo)]}
    clock=rospy.Publisher('/clock',Clock,queue_size=32,latch=True,tcp_nodelay=True)
    subs=[rospy.Subscriber('/lab6_fast/status',String,status,queue_size=32,tcp_nodelay=True),
          rospy.Subscriber('/lab6_fast/relative_pose',PoseStamped,rel,queue_size=32,tcp_nodelay=True),
          rospy.Subscriber('/lab6_fast/estimated_pose',PoseStamped,pose,queue_size=32,tcp_nodelay=True),
          rospy.Subscriber('/clock',Clock,clock_callback,queue_size=32,tcp_nodelay=True)]
    rospy.set_param('/shared_frontend/T_body_camera',TBC.ravel().tolist());rospy.set_param('/shared_frontend/output_dir',str(OUT/'frontend'))
    rospy.set_param('/fast_backend/output_dir',str(OUT/'backend'));rospy.set_param('/fast_backend/workers',args.workers);rospy.set_param('/fast_backend/window',window)
    launch([sys.executable,str(HERE/'fast_backend.py')],OUT/'backend.log')
    launch([str(HERE/'build/shared_frontend')]+['/shared_frontend/'+k+':=/office_input/'+k for k in pubs],OUT/'frontend.log')
    wait(lambda:all(pub.get_num_connections()==1 for pub in pubs.values()) and all(sub.get_num_connections()>0 for sub in subs))
    if args.demo:
        (OUT/'DEMO_READY').touch()
        wait(lambda:(OUT/'GUI_READY').exists(),timeout=60)
    pubs['camera_info'].publish(data.info);time.sleep(.2);start=time.monotonic();report['startup_seconds']=start-startup_start
    with (OUT/'input_stamps.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['index','stamp_ns','gt_interpolation_bracket_ns','sent_wall','send_lateness_s'])
        for ns,rgb,depth,odom,bracket in data.frames():
            while args.demo and (OUT/'GUI_PAUSE').exists():time.sleep(.05)
            while len(sent)-len(statuses)>=window:
                count=len(statuses);wait(lambda:len(statuses)>count)
            if errors:raise RuntimeError(str(errors[-1]))
            if args.rate and not args.demo:
                due=start+(ns-(sent[0] if sent else ns))*1e-9/args.rate
                delay=due-time.monotonic()
                if delay>0:time.sleep(delay)
                lateness[ns]=max(0.,time.monotonic()-due)
            elif args.rate:
                due=sent_wall[sent[-1]]+(ns-sent[-1])*1e-9/args.rate if sent else time.monotonic()
                delay=due-time.monotonic()
                if delay>0:time.sleep(delay)
                lateness[ns]=max(0.,time.monotonic()-due)
            else:lateness[ns]=0.
            sent_wall[ns]=time.monotonic();clock.publish(Clock(rospy.Time(ns//10**9,ns%10**9)))
            pubs['rgb'].publish(rgb);pubs['depth'].publish(depth);pubs['ground_truth'].publish(odom)
            sent.append(ns);writer.writerow([len(sent)-1,ns,bracket,sent_wall[ns],lateness[ns]])
            if args.demo:f.flush()
            if len(sent)%100==0:print('PROGRESS',len(sent),'seconds',round(time.monotonic()-start,2),flush=True)
            if args.limit and len(sent)>=args.limit:break
    n=len(sent)
    if not args.limit:assert n==3890
    wait(lambda:len(statuses)==n and len(relative)==len(poses)==n-1)
    elapsed=time.monotonic()-start
    assert [d['stamp_ns'] for d in statuses]==sent and relative==poses==sent[1:]
    report.update(processed_frames=n,full_sequence=n==3890,elapsed_seconds=elapsed,frames_per_second=n/elapsed,
                  source_seconds=(sent[-1]-sent[0])*1e-9,relative_messages=len(relative),world_messages=len(poses))
    lat=np.array([pose_wall[ns]-sent_wall[ns] for ns in sent[1:]])
    report['latency_seconds']=dict(median=float(np.median(lat)),p95=float(np.percentile(lat,95)),max=float(np.max(lat)))
    ls=np.array(list(lateness.values()));report['send_lateness_seconds']=dict(median=float(np.median(ls)),p95=float(np.percentile(ls,95)),max=float(np.max(ls)))
    stop()
    rows=list(csv.DictReader((OUT/'backend/metrics.csv').open()));assert len(rows)==n-1 and [int(r['stamp_ns']) for r in rows]==sent[1:]
    hashes=[json.loads(s) for s in (OUT/'backend/input_hashes.jsonl').read_text().splitlines()];assert [h['stamp_ns'] for h in hashes]==sent[1:]
    report['converged']=sum(r['converged']=='True' for r in rows);report['translation']={}
    for name,sub in [('all_pairs',rows),('baseline_ge_1mm',[r for r in rows if float(r['baseline_m'])>=.001])]:
        x=np.array([float(r['translation_error']) for r in sub]);report['translation'][name]=dict(n=len(x),median=float(np.median(x)),mean=float(np.mean(x)),p95=float(np.percentile(x,95)),max=float(np.max(x)),over90deg=int(np.sum(x>np.sqrt(2))))
    report['success']=True
except KeyboardInterrupt:
    report.update(stopped_by_user=True,processed_frames=len(sent),relative_messages=len(relative),world_messages=len(poses))
    print('DEMO_STOPPED_BY_USER',flush=True)
except Exception as e:report['failure']=repr(e);raise
finally:
    stop();rospy.signal_shutdown('Owned fast run complete')
    with lock:capture.close()
    (OUT/'STATUS_EVENTS.json').write_text(json.dumps(statuses,indent=2)+'\n')
    (OUT/'SUMMARY.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2),flush=True)
