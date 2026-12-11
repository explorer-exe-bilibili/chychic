
import sys, json
sys.path.insert(0, r"D:/src/repo/.DIODE/chychic/host")
import cv2
from vision.rings import RingDetector
p=r"D:/src/repo/.DIODE/chychic/host/logs/ring_lab/user_c_pose_miss_raw.jpg"
img=cv2.imread(p)
det=RingDetector(); rs=det.detect(img)
print('shape',img.shape,'rings',[(r.number,round(r.cx,1),round(r.cy,1),round(r.radius,1),r.circles,round(r.score,2)) for r in rs],det.last_debug['mode'])
print('timings',{k:round(v,1) for k,v in det.last_debug['timings'].items()})
print('scales',det.last_debug.get('digit_scales'))
print('digits',json.dumps(det.last_debug['digit_candidates'],ensure_ascii=False,indent=1))
print('digit_rings',json.dumps(det.last_debug['digit_rings'],ensure_ascii=False))
print('ring_cand',json.dumps(det.last_debug['ring_candidates'],ensure_ascii=False)[:2000])
print('grouping',det.last_debug['grouping'])
