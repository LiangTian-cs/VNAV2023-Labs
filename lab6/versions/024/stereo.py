"""Independent diagnostic. Keep original depth intact. Derive left-camera Z from stereo."""
from pathlib import Path
import cv2 as cv,rosbag,numpy as np,sys
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
cv.setNumThreads(1)
d=Path(__file__).resolve().parent
left='/tesse/left_cam/rgb/image_raw';right='/tesse/right_cam/rgb/image_raw';depth='/tesse/depth_cam/mono/image_raw'
st=cv.StereoSGBM_create(minDisparity=0,numDisparities=96,blockSize=5,P1=200,P2=800,disp12MaxDiff=1,uniquenessRatio=12,speckleWindowSize=80,speckleRange=2,mode=cv.STEREO_SGBM_MODE_SGBM_3WAY)
pending={};rows=[]
fig,axes=plt.subplots(3,4,figsize=(7,3.7),layout='constrained')
with rosbag.Bag(sys.argv[1]) as bag,rosbag.Bag(str(d/'derived.bag'),'w') as out:
 for topic,m,t in bag.read_messages(topics=[left,right,depth,'/current_state','/tesse/left_cam/camera_info','/tesse/depth_cam/camera_info']):
    if topic!=depth:out.write(topic,m,t)
    if topic=='/tesse/left_cam/camera_info':fx=m.K[0]
    if topic not in (left,right,depth):continue
    ns=m.header.stamp.to_nsec()
    group=pending.setdefault(ns,{})
    group[topic]=m
    if len(group)!=3:continue
    del pending[ns]
    l,r=[np.frombuffer(group[k].data,np.uint8).reshape(480,720,3) for k in [left,right]]
    a,b=[cv.cvtColor(im,cv.COLOR_RGB2GRAY) for im in [l,r]]
    zmsg=group[depth];raw=np.frombuffer(zmsg.data,np.float32).reshape(a.shape)
    disp=st.compute(a,b)/16.
    z=np.divide(.10*fx,disp,out=np.zeros(a.shape,np.float32),where=disp>1.)
    mask=(z>0)&(raw>.1)&(raw<40)
    rows.append([ns,(z>0).mean(),mask.sum(),np.median(abs(raw[mask]-z[mask])/z[mask]) if mask.any() else np.nan])
    if len(rows) in [28,55,75,110]:
        j=[28,55,75,110].index(len(rows))
        axes[0,j].imshow(l)
        for ax,im in zip(axes[1:,j],[raw,z]):
            ax.imshow(im,vmin=0,vmax=15,cmap='viridis')
        for ax in axes[:,j]:ax.axis('off')
    zmsg.data=z.tobytes()
    out.write(depth,zmsg,t)
assert len(rows)==162 and not pending
np.savetxt(d/'depth_check.csv',rows,delimiter=',',header='stamp_ns,coverage,overlap,median_abs_relative_disagreement')
print('median coverage; pixels; abs relative mismatch',np.nanmedian(rows,axis=0))
fig.savefig(d/'stereo.jpg',dpi=185)
