import rclpy, time, sys
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
from scipy.cluster.hierarchy import fcluster, linkage
rclpy.init(); n=Node('precheck')
fr=[]
def cb(m):
    if len(fr)<3:
        fr.append(np.array([[p[0],p[1],p[2]] for p in pc2.read_points(m,field_names=('x','y','z'),skip_nans=True)]))
n.create_subscription(PointCloud2,'/velodyne_points',cb,10)
t0=time.time()
while time.time()-t0<20 and len(fr)<3: rclpy.spin_once(n,timeout_sec=0.2)
rclpy.shutdown()
res=[]
for fi,P in enumerate(fr,1):
    r=np.linalg.norm(P,axis=1); S=P[(r>0.9)&(r<2.6)]
    v=0.02; key=np.floor(S/v).astype(np.int64)
    _,idx=np.unique(key,axis=0,return_index=True); D=S[idx]
    Z=linkage(D,method='single'); lab=fcluster(Z,t=0.10,criterion='distance')
    best=None
    for L in np.unique(lab):
        C=D[lab==L]
        if len(C)<60: continue
        c=C.mean(axis=0); dist=np.linalg.norm(c)
        Q=C-c; U,s,vt=np.linalg.svd(Q,full_matrices=False); e=Q@vt.T
        w,h=e[:,0].ptp(),e[:,1].ptp(); diag=np.hypot(w,h)
        if abs(diag-1.100)>0.20 or s[2]/s[0]>0.10: continue
        if best is None or abs(diag-1.100)<abs(best[0]-1.100): best=(diag,C,c,e,vt,w,h,dist,s)
    if best is None:
        print(f"[F{fi}] 보드 후보 없음"); continue
    diag,C,c,e,vt,w,h,dist,s=best
    voff=abs(e[:,1].mean()-(e[:,1].max()+e[:,1].min())/2)
    uoff=abs(e[:,0].mean()-(e[:,0].max()+e[:,0].min())/2)
    nv=vt[2]; los=c/np.linalg.norm(c)
    inc=np.degrees(np.arccos(min(1,abs(nv@los))))
    az=np.degrees(np.arctan2(c[1],c[0])); el=np.degrees(np.arctan2(c[2],np.linalg.norm(c[:2])))
    rings=160/(dist*34.9)
    res.append((dist,w,h,voff,uoff,inc,az,el,rings,len(C)))
    print(f"[F{fi}] {len(C):4d}pt 거리 {dist:.2f} 가로 {w:.3f} 세로 {h:.3f}({(h-0.610)*100:+.1f}cm) 기울기 {inc:4.1f}° 방위 {az:6.1f}° 고도 {el:+5.1f}° 무게중심 세로{voff*100:.1f}/가로{uoff*100:.1f}cm 구멍링 {rings:.1f}")
if res:
    a=np.array(res)
    print(f"\n평균: 거리 {a[:,0].mean():.2f} m  기울기 {a[:,5].mean():.1f}°  세로오차 {(a[:,2].mean()-0.610)*100:+.1f} cm  무게중심 {a[:,3].mean()*100:.1f} cm  구멍링 {a[:,8].mean():.1f}")
    checks=[("무게중심 <= 2.5 cm", a[:,3].mean()<=0.025, f"{a[:,3].mean()*100:.1f} cm"),
            ("세로오차 <= 3.5 cm", abs(a[:,2].mean()-0.610)<=0.035, f"{(a[:,2].mean()-0.610)*100:+.1f} cm"),
            ("구멍링 >= 2.4",     a[:,8].mean()>=2.4, f"{a[:,8].mean():.1f}")]
    allok=True
    for name,good,val in checks:
        print(f"  [{'OK ' if good else '실패'}] {name:20s} = {val}"); allok&=good
    print("\n==> 캡처 진행" if allok else "\n==> 조건 미달, 보류")
    sys.exit(0 if allok else 1)
sys.exit(1)
