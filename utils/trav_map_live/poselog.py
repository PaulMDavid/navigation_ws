import json,sys,time,numpy as np,rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data as S
rclpy.init(); n=rclpy.create_node('pose_at_rest'); P=[]; st=[]
def f(m):
    p,q=m.pose.pose.position,m.pose.pose.orientation; P.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.x,p.y,p.z,q.x,q.y,q.z,q.w))
n.create_subscription(Odometry,'/cuvslam/camera_odometry',f,S); n.create_subscription(String,'/cuvslam/status',lambda m:st.append(json.loads(m.data)),10)
T=float(sys.argv[2]); e=time.time()+T+2
while time.time()<e: rclpy.spin_once(n,timeout_sec=.1)
A=np.array(P); d=np.linalg.norm(A[:,1:4]-A[0,1:4],axis=1); s=np.linalg.norm(np.diff(A[:,1:4],axis=0),axis=1); dt=np.diff(A[:,0])
a=np.degrees(2*np.arccos(np.clip(abs(A[:,4:]@A[0,4:]),0,1)))
print(f"{sys.argv[1]:12s} {len(A)/T:.1f} Hz | max shift {100*d.max():.1f} cm {a.max():.1f} deg | steps >1 cm: {(s>.01).sum()}, largest {100*s.max():.1f} cm | frame gaps >100 ms: {(dt>.1).sum()} | jumps {st[0]['jumps']}->{st[-1]['jumps']} state {set(x['state'] for x in st)} still {set(x['still'] for x in st)} latency {np.median([x['latency_ms'] for x in st]):.0f} ms",flush=True)
