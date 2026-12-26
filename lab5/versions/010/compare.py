"""Full adjacent pairs; use existing full SIFT/LK CSV as controls."""
from pathlib import Path
import cv2 as cv, numpy as np, rosbag, ctypes as ct, json, csv, time, sys
here=Path(__file__).resolve().parent
lab=here.parents[1]
out=here/'rerun'
out.mkdir(exist_ok=True)
cv.setNumThreads(1)
cv.setRNGSeed(20261022)
lib=ct.CDLL(str(here/'surf.so'))
lib.extract_surf.argtypes=[ct.c_void_p,ct.c_int,ct.c_int,ct.c_void_p,ct.c_int]
orb=cv.ORB_create(nfeatures=1000)
fast=cv.FastFeatureDetector_create(20,True)
brief=cv.xfeatures2d.BriefDescriptorExtractor_create(32)
def describe(g,method):
    if method=='SURF':
        buf=np.empty((20000,66),np.float32)
        n=lib.extract_surf(g.ctypes.data,*g.shape,buf.ctypes.data,len(buf))
        if n<0:raise RuntimeError(n)
        return buf[:n,:2].copy(),buf[:n,2:].copy()
    if method=='ORB': k,d=orb.detectAndCompute(g,None)
    elif method=='FAST_BRIEF': k,d=brief.compute(g,fast.detect(g,None))
    else: raise ValueError(method)
    return np.float32([p.pt for p in k]).reshape(-1,2),d
def compare(prev,cur,m):
    x,d=prev;y,e=cur
    if d is None or e is None or len(e)<2:return [len(x),len(y),0,0,0,0.,0]
    matcher=cv.FlannBasedMatcher() if m=='SURF' else cv.BFMatcher(cv.NORM_HAMMING)
    pairs=matcher.knnMatch(d,e,k=2)
    good=[r[0] for r in pairs if len(r)==2 and r[0].distance<.8*r[1].distance]
    ok=0;count=0
    if len(good)>=8:
        try:
            F,mask=cv.findFundamentalMat(np.float32([x[k.queryIdx] for k in good]),np.float32([y[k.trainIdx] for k in good]),cv.FM_RANSAC,3.,.99)
            if F is not None and F.shape==(3,3) and np.isfinite(F).all() and mask is not None and mask.size==len(good):
                ok=1;count=int(mask.sum())
        except cv.error:pass
    return [len(x),len(y),sum(bool(v) for v in pairs),len(good),count,count/len(good) if good else 0.,ok]
def images(key):
    if key=='box':
        for j,n in enumerate(['box','box_in_scene']):
            yield j,cv.imread(str(lab/'feature_tracking/images'/(n+'.png')),0)
        return
    with rosbag.Bag(str(sorted((Path('/root/autodl-tmp/vnav2023/lab5/data/official')).glob('*.bag'))[int(key)])) as b:
        for _,msg,_ in b.read_messages(topics=['/camera/color/image_raw','/tesse/left_cam/rgb/image_raw']):
            assert msg.encoding in ['rgb8','bgr8']
            v=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:3*msg.width].reshape(msg.height,msg.width,3)
            yield msg.header.stamp.to_nsec(),cv.cvtColor(v,cv.COLOR_RGB2GRAY if msg.encoding=='rgb8' else cv.COLOR_BGR2GRAY)
def run(key,method):
    prev=None;rows=[];last=None;start=time.monotonic()
    with (out/f'{key}_{method}.csv').open('x') as fp:
        w=csv.writer(fp);w.writerow(['stamp_ns','kp1','kp2','raw','good','inliers','ratio','valid'])
        for k,(stamp,img) in enumerate(images(key)):
            if last is not None:assert stamp>last
            last=stamp
            desc=describe(img,method)
            if k:
                row=compare(prev,desc,method);rows.append(row);w.writerow([stamp,*row])
            prev=desc
            if k%300==0:print(key,method,k,flush=True)
    assert len(rows)=={'box':1,'0':1583,'1':1385}[key]
    print('SUMMARY',key,method,len(rows),np.mean(rows,axis=0).round(6).tolist(),round(time.monotonic()-start,2),flush=True)
def flow(key):
    fields=[]
    for k,(stamp,img) in enumerate(images(key)):
        if k==0:prev=img;continue
        if k in [100,400,900,1200]:
            f=cv.calcOpticalFlowFarneback(prev,img,None,.5,3,15,3,5,1.2,0)
            mag,ang=cv.cartToPolar(f[:,:,0],f[:,:,1]);assert np.isfinite(mag).all()
            val=np.clip(mag*255/10,0,255).astype('uint8')
            hsv=np.dstack(((ang*90/np.pi).astype('uint8'),np.full_like(val,255),val))
            cv.imwrite(str(out/f'flow_{key}_{k}.png'),np.hstack((cv.cvtColor(prev,cv.COLOR_GRAY2BGR),cv.cvtColor(hsv,cv.COLOR_HSV2BGR))))
            fields.append([k,stamp,*np.percentile(mag,[50,95]).tolist()])
        prev=img
    (out/f'flow_{key}.json').write_text(json.dumps(fields));print('FLOW',key,fields,flush=True)
if __name__=='__main__':
    for key in ['box','0','1']:
        if sys.argv[1]=='flow':
            if key!='box':flow(key)
        else:run(key,sys.argv[1])
