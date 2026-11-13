import concurrent.futures,csv,hashlib,json,multiprocessing,queue,threading,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from robust_pose import CONFIG
from worker import initialize,warmup,estimate
HERE=Path(__file__).resolve().parent
class Backend:
    def __init__(self):
        lock=json.loads((HERE/'MODEL_LOCK.json').read_text())
        assert hashlib.sha256((HERE/'robust_pose.py').read_bytes()).hexdigest()==lock['robust_pose_sha256'] and CONFIG==lock['config']
        self.out=Path(rospy.get_param('~output_dir'));self.workers=int(rospy.get_param('~workers',4));self.window=int(rospy.get_param('~window',8))
        self.pool=concurrent.futures.ProcessPoolExecutor(max_workers=self.workers,mp_context=multiprocessing.get_context('spawn'),initializer=initialize)
        [f.result(timeout=60) for f in [self.pool.submit(warmup) for _ in range(self.workers)]]
        self.queue=queue.Queue(maxsize=self.window);self.last=None;self.count=0
        self.metrics=(self.out/'metrics.csv').open('w');self.hashes=(self.out/'input_hashes.jsonl').open('w');self.candidates=(self.out/'hybrid_candidates.jsonl').open('w')
        self.writer=csv.DictWriter(self.metrics,['stamp_ns','status','converged','rotation_chordal','rotation_rad','translation_error','baseline_m','nfev','chosen','low_parallax','ambiguous','worker_seconds','queue_seconds'])
        self.writer.writeheader();self.metrics.flush()
        self.relative=rospy.Publisher('/lab6_fast/relative_pose',PoseStamped,queue_size=32,tcp_nodelay=True)
        self.pose=rospy.Publisher('/lab6_fast/estimated_pose',PoseStamped,queue_size=32,tcp_nodelay=True)
        self.status=rospy.Publisher('/lab6_fast/status',String,queue_size=32,tcp_nodelay=True)
        self.thread=threading.Thread(target=self.drain,daemon=True);self.thread.start()
        self.sub=rospy.Subscriber('/shared_frontend/packet',String,self.receive,queue_size=32,buff_size=64*1024**2,tcp_nodelay=True)
    def receive(self,msg):
        received=time.monotonic();packet=json.loads(msg.data);ns=int(packet['stamp_ns'])
        try:
            if 'error' in packet:raise RuntimeError(packet['error'])
            if self.last is not None and ns<=self.last:raise RuntimeError('Nonmonotonic feature packet')
            self.last=ns
            if packet['initialize']:self.queue.put((packet,None,received));return
            rays=np.asarray(packet['rays'],dtype='<f8');K=np.asarray(packet['K'],dtype='<f8').reshape(3,3)
            initials={m:np.array(T).reshape(3,4) for m,T in enumerate(packet['legacy'][:2]) if T is not None}
            self.hashes.write(json.dumps(dict(stamp_ns=ns,previous_stamp_ns=packet['previous_stamp_ns'],seed=packet['seed'],matches=len(rays),
                rays_sha256=hashlib.sha256(rays.tobytes()).hexdigest(),K_sha256=hashlib.sha256(K.tobytes()).hexdigest(),initials={str(m):T.tolist() for m,T in initials.items()},profile=packet['profile']),separators=(',',':'))+'\n')
            future=self.pool.submit(estimate,rays,K,initials,int(packet['seed']))
            self.queue.put((packet,future,received))
        except Exception as e:self.error(ns,e,packet)
    def error(self,ns,error,packet):
        (self.out/f'ERROR_{ns}.json').write_text(json.dumps(dict(error=repr(error),packet=packet),indent=2)+'\n')
        self.status.publish(String(json.dumps(dict(stamp_ns=ns,event='ERROR',error=repr(error)))))
    def message(self,T,ns,frame):
        m=PoseStamped();m.header.stamp=rospy.Time(ns//10**9,ns%10**9);m.header.frame_id=frame
        m.pose.position.x,m.pose.position.y,m.pose.position.z=T[:3,3].tolist();q=Rotation.from_matrix(T[:3,:3]).as_quat()
        m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=q.tolist();return m
    def drain(self):
        while True:
            item=self.queue.get()
            if item is None:return
            packet,future,received=item;ns=int(packet['stamp_ns'])
            try:
                if future is None:
                    self.status.publish(String(json.dumps(dict(stamp_ns=ns,event='INITIALIZED'))));continue
                result=future.result(timeout=90);c=result['hybrid'];T=np.eye(4);T[:3]=np.array(c['T'])
                if not np.isfinite(T).all():raise RuntimeError('Nonfinite hybrid model')
                truth=np.array(packet['truth_relative']).reshape(3,4);previous=np.array(packet['previous_world_camera']).reshape(4,4)
                baseline=np.linalg.norm(truth[:,3]);error=np.linalg.norm(truth[:,3]/baseline-T[:3,3]) if baseline>1e-6 else float('nan')
                chordal=np.linalg.norm(truth[:,:3]-T[:3,:3]);angle=np.arccos(np.clip((np.trace(truth[:,:3].T@T[:3,:3])-1)/2,-1,1))
                queued=time.monotonic()-received
                self.writer.writerow(dict(stamp_ns=ns,status='ESTIMATED',converged=c['converged'],rotation_chordal=chordal,rotation_rad=angle,
                    translation_error=error,baseline_m=baseline,nfev=c['nfev'],chosen=c['chosen_initializer'],low_parallax=c['quality']['low_parallax'],
                    ambiguous=c['ambiguous'],worker_seconds=result['seconds'],queue_seconds=queued))
                self.candidates.write(json.dumps(dict(stamp_ns=ns,hybrid=c,candidate_statuses=result['candidate_statuses'],failures=result['failures']),separators=(',',':'))+'\n')
                self.count+=1
                if self.count%32==0:
                    self.metrics.flush();self.hashes.flush();self.candidates.flush()
                self.relative.publish(self.message(T,ns,'previous_camera'));display=T.copy();display[:3,3]*=baseline
                self.pose.publish(self.message(previous@display,ns,packet['world_frame_id']))
                self.status.publish(String(json.dumps(dict(stamp_ns=ns,event='PROCESSED',converged=c['converged'],worker_seconds=result['seconds'],queue_seconds=queued))))
            except Exception as e:self.error(ns,e,packet)
    def close(self):
        self.sub.unregister();self.queue.put(None);self.thread.join(timeout=10);self.pool.shutdown(wait=True,cancel_futures=True)
        self.metrics.close();self.hashes.close();self.candidates.close()
if __name__=='__main__':
    rospy.init_node('fast_backend');node=Backend()
    try:rospy.spin()
    finally:node.close()
