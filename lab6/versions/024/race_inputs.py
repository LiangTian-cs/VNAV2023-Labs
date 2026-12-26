"""Read original ROS1 messages; interpolate only GT, never image or depth data."""
import copy, collections
from pathlib import Path
import numpy as np
import rosbag, rospy
from scipy.spatial.transform import Rotation, Slerp

ROOT=Path('/root/autodl-tmp/vnav2023')
import os
BAG=Path(os.environ['VNAV_RGBD'])
RGB='/tesse/left_cam/rgb/image_raw'
DEPTH='/tesse/depth_cam/mono/image_raw'
INFO='/tesse/left_cam/camera_info'
DINFO='/tesse/depth_cam/camera_info'
ODOM='/current_state'
# Source: VNAV2023 lab6/src/pose_estimation.cpp, T_camera_body assignment.
TBC=np.array([[0,0,1,0],[-1,0,0,.05],[0,-1,0,0],[0,0,0,1]],dtype=float)

class Inputs:
    def __init__(self):
        self.odoms=[];self.info=None;self.depth_info=None
        self.stamps={RGB:[],DEPTH:[]};self.camera_models=set();self.tf_edges=set()
        with rosbag.Bag(str(BAG)) as bag:
            self.total_messages=bag.get_message_count()
            for topic,m,t in bag.read_messages(topics=[ODOM,INFO,DINFO,'/tf']):
                if topic==ODOM:self.odoms.append(m)
                elif topic in (INFO,DINFO):
                    if topic==INFO and self.info is None:self.info=m
                    if topic==DINFO and self.depth_info is None:self.depth_info=m
                    self.camera_models.add((m.width,m.height,tuple(m.K),tuple(m.D)))
                else:
                    for tf in m.transforms:self.tf_edges.add((tf.header.frame_id,tf.child_frame_id))
        assert self.info is not None and self.depth_info is not None
        assert len(self.camera_models)==1,'Changing/mismatched RGB-depth calibration requires explicit handling'
        self.times=np.array([m.header.stamp.to_nsec() for m in self.odoms],dtype=np.int64)
        assert np.all(np.diff(self.times)>0)
        self.positions=np.array([[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z] for m in self.odoms])
        quats=np.array([[m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w] for m in self.odoms])
        self.slerp=Slerp((self.times-self.times[0])*1e-9,Rotation.from_quat(quats))

    def odom_at(self,ns):
        assert self.times[0]<=ns<=self.times[-1]
        j=min(max(int(np.searchsorted(self.times,ns)),1),len(self.times)-1);i=j-1
        alpha=(ns-self.times[i])/(self.times[j]-self.times[i])
        p=(1-alpha)*self.positions[i]+alpha*self.positions[j]
        q=self.slerp([(ns-self.times[0])*1e-9]).as_quat()[0]
        m=copy.deepcopy(self.odoms[i]);m.header.stamp=rospy.Time(ns//10**9,ns%10**9)
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=p.tolist()
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=q.tolist()
        return m,int(self.times[j]-self.times[i])

    def frames(self):
        pending={};previous=None
        with rosbag.Bag(str(BAG)) as bag:
            for topic,m,t in bag.read_messages(topics=[RGB,DEPTH]):
                ns=m.header.stamp.to_nsec()
                if not self.times[0]<=ns<=self.times[-1]:continue
                self.stamps[topic].append(ns)
                pair=pending.setdefault(ns,{})
                assert topic not in pair,'Duplicate image timestamp'
                pair[topic]=m
                if len(pair)==2:
                    assert previous is None or ns>previous
                    previous=ns;rgb,depth=pair[RGB],pair[DEPTH];del pending[ns]
                    assert (rgb.width,rgb.height)==(self.info.width,self.info.height)==(depth.width,depth.height)
                    assert rgb.encoding=='rgb8' and depth.encoding=='32FC1'
                    if not self.times[0]<=ns<=self.times[-1]:continue
                    odom,bracket=self.odom_at(ns)
                    yield ns,rgb,depth,odom,bracket
                assert len(pending)<=10,'RGB/depth synchronization mismatch'
        assert not pending and self.stamps[RGB]==self.stamps[DEPTH]
