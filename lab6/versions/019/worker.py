"""Spawned numerical workers: no GT/depth/ROS access; locked estimator unchanged."""
import os,time
import cv2,numpy as np
from robust_pose import solve
def initialize():cv2.setNumThreads(1)
def warmup():
    time.sleep(.05);return os.getpid()
def estimate(rays,K,initials,seed):
    start=time.monotonic()
    result=solve(rays,K,initials,seed,known_R=None)
    return dict(hybrid=result['outputs']['hybrid'],failures=result['failures'],seconds=time.monotonic()-start,
        candidate_statuses=[dict(label=c['label'],converged=c['converged'],nfev=c['nfev'],status=c['status'],cost=c['quality']['robust_cost']) for c in result['candidates']])
