"""Process-local NumPy shim and execute the configured camera orientation request."""
import sys,numpy as np,cv_bridge
from pathlib import Path
from tesse_ros_bridge import utils
parse=utils.parse_cam_data
def camera(xml):
 print('CAM_XML',repr(xml),flush=True)
 data=parse(xml)
 return data
utils.parse_cam_data=camera
class Compat(np.ndarray):
 def tostring(self,*args,**kwargs):return self.tobytes(*args,**kwargs)
convert=cv_bridge.CvBridge.cv2_to_imgmsg
def imgmsg(self,im,*a,**kw):
 return convert(self,im.view(Compat),*a,**kw)
cv_bridge.CvBridge.cv2_to_imgmsg=imgmsg
sys.argv=sys.argv[1:]
src=Path(sys.argv[0]).read_text()
old='            # Set orientation\n            while resp is None:'
assert old in src
src=src.replace(old,'            resp = None\n            while resp is None:',1)
exec(compile(src,sys.argv[0],'exec'),dict(__file__=sys.argv[0],__name__='__main__'))
