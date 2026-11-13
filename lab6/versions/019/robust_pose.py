"""Image-only robust two-view estimators. No truth/depth/path access in this module."""
import time
import cv2,numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

CONFIG=dict(loss='cauchy',pixel_scale=.5,max_nfev=80,magsac_threshold_px=1.,
            probability=.999,ransac_iterations=2000,low_parallax_deg=.1)
def unit(x):
    n=np.linalg.norm(x)
    if n<1e-12:raise ValueError('Undefined translation direction')
    return x/n
def skew(t):
    x,y,z=t;return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
def tangent(t):
    e=np.eye(3)[np.argmin(abs(t))];u=unit(np.cross(t,e));return np.column_stack([u,np.cross(t,u)])
def sphere(t,B,v):
    a=np.linalg.norm(v)
    return unit(np.cos(a)*t+np.sinc(a/np.pi)*(B@v))
def points(rays):
    return rays[:,:3]/rays[:,2,None],rays[:,3:]/rays[:,5,None]
def sampson(R,t,p,q,f):
    E=skew(t)@R;Eq=q@E.T;Etp=p@E
    return f*np.sum(p*Eq,axis=1)/np.sqrt(np.maximum(np.sum(Eq[:,:2]**2+Etp[:,:2]**2,axis=1),1e-20))
def cost(r):return float(np.mean(CONFIG['pixel_scale']**2*np.log1p((r/CONFIG['pixel_scale'])**2)))
def positive(R,t,p,q,mask):
    if not np.any(mask):return 0
    P1=np.c_[np.eye(3),np.zeros(3)];P2=np.c_[R.T,-R.T@t]
    X=cv2.triangulatePoints(P1,P2,p[mask,:2].T,q[mask,:2].T)
    valid=np.abs(X[3])>1e-12;Y=X[:3]/np.where(valid,X[3],1)
    other=R.T@(Y-t[:,None])
    return int(np.sum(valid&(Y[2]>0)&(other[2]>0)))
def resolve_sign(R,t,p,q,f):
    support=np.abs(sampson(R,t,p,q,f))<=1.
    pos=positive(R,t,p,q,support);neg=positive(R,-t,p,q,support)
    return (-t if neg>pos else t),max(pos,neg),int(support.sum())
def quality(R,t,p,q,f):
    r=sampson(R,t,p,q,f);t,pos,n=resolve_sign(R,t,p,q,f)
    a=p/np.linalg.norm(p,axis=1)[:,None];b=q/np.linalg.norm(q,axis=1)[:,None]
    angle=np.degrees(np.arccos(np.clip(np.sum(a*(b@R.T),axis=1),-1,1)))
    active=np.abs(r)<=1.
    parallax=float(np.median(angle[active])) if np.any(active) else float(np.median(angle))
    return t,dict(robust_cost=cost(r),median_abs_residual_px=float(np.median(abs(r))),
                  p95_abs_residual_px=float(np.percentile(abs(r),95)),inliers=n,
                  positive=pos,positive_fraction=pos/max(n,1),median_parallax_deg=parallax,
                  low_parallax=parallax<CONFIG['low_parallax_deg'])
def refine(rays,K,initial,label,fixed_rotation=False):
    start=time.monotonic();p,q=points(rays);f=float(np.sqrt(K[0,0]*K[1,1]))
    R0=initial[:,:3].copy();t0=unit(initial[:,3]);B=tangent(t0)
    def pose(x):
        return (R0,sphere(t0,B,x)) if fixed_rotation else (Rotation.from_rotvec(x[:3]).as_matrix()@R0,sphere(t0,B,x[3:]))
    def fun(x):
        R,t=pose(x);return sampson(R,t,p,q,f)
    x0=np.zeros(2 if fixed_rotation else 5)
    scale=np.array([.3,.3] if fixed_rotation else [.02,.02,.02,.3,.3])
    fit=least_squares(fun,x0,loss='cauchy',f_scale=CONFIG['pixel_scale'],x_scale=scale,
                      max_nfev=CONFIG['max_nfev'],ftol=1e-9,xtol=1e-9,gtol=1e-9)
    R,t=pose(fit.x);t,stats=quality(R,t,p,q,f)
    return dict(label=label,T=np.c_[R,t].tolist(),quality=stats,converged=bool(fit.success),
                status=int(fit.status),message=fit.message,nfev=int(fit.nfev),
                njev=int(fit.njev or 0),decision=fit.x.tolist(),initial=initial.tolist(),
                initial_cost=cost(fun(x0)),seconds=time.monotonic()-start)
def magsac_initial(rays,K,seed):
    cv2.setRNGSeed(int(seed));p,q=points(rays)
    a=(p@K.T)[:,:2];b=(q@K.T)[:,:2]
    E,mask=cv2.findEssentialMat(a,b,K,method=cv2.USAC_MAGSAC,prob=CONFIG['probability'],
                threshold=CONFIG['magsac_threshold_px'],maxIters=CONFIG['ransac_iterations'])
    if E is None:raise RuntimeError('MAGSAC did not return an essential matrix')
    ids=mask.ravel().astype(bool);f=float(np.sqrt(K[0,0]*K[1,1]));candidates=[]
    for offset in range(0,E.shape[0],3):
        A,B,t=cv2.decomposeEssentialMat(E[offset:offset+3])
        for Rcv in [A,B]:
            for sign in [-1,1]:
                R=Rcv.T;t12=-R@t.ravel()*sign
                candidates.append((positive(R,t12,p,q,ids),-cost(sampson(R,t12,p,q,f)),np.c_[R,t12]))
    # Avoid recoverPose's default finite-depth cutoff, which can discard small-baseline points.
    return max(candidates,key=lambda x:(x[0],x[1]))[2]
def solve(rays,K,initials,seed,known_R=None):
    candidates=[];failures=[];outputs={}
    for method in [0,1]:
        try:
            c=refine(rays,K,initials[method],f'robust_{method}')
            candidates.append(c);outputs[c['label']]=c
        except Exception as e:failures.append(dict(label=f'robust_{method}',error=repr(e)))
    if known_R is not None:
        try:
            initial=initials[2].copy();initial[:,:3]=known_R
            c=refine(rays,K,initial,'robust_2',True);outputs[c['label']]=c
        except Exception as e:failures.append(dict(label='robust_2',error=repr(e)))
    try:
        initial=magsac_initial(rays,K,seed);c=refine(rays,K,initial,'magsac_robust')
        candidates.append(c)
    except Exception as e:failures.append(dict(label='magsac_robust',error=repr(e)))
    if candidates:
        admissible=[c for c in candidates if c['quality']['positive_fraction']>=.5] or candidates
        ordered=sorted(admissible,key=lambda c:c['quality']['robust_cost']);chosen=ordered[0]
        hybrid=dict(chosen);hybrid['label']='hybrid';hybrid['chosen_initializer']=chosen['label'];hybrid['ambiguous']=False
        for other in ordered[1:]:
            near=other['quality']['robust_cost']<=chosen['quality']['robust_cost']*1.01+1e-12
            angle=np.degrees(np.arccos(np.clip(np.dot(np.array(chosen['T'])[:,3],np.array(other['T'])[:,3]),-1,1)))
            if near and angle>30:hybrid['ambiguous']=True
        outputs['hybrid']=hybrid
    p,q=points(rays);a=(p@K.T)[:,:2];b=(q@K.T)[:,:2]
    _,hm=cv2.findHomography(a,b,cv2.USAC_MAGSAC,1.,maxIters=2000,confidence=.999)
    return dict(outputs=outputs,candidates=candidates,failures=failures,
                homography_inliers=int(hm.sum()) if hm is not None else 0,
                input_matches=len(rays),config=CONFIG)
