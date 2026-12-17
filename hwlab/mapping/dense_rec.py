# Records depth frames + GICP pose at ~5 Hz for an offline dense map. Usage: dense_rec.py <outdir>
import rclpy, numpy as np, sys, os, time, bisect
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
import tf2_ros
def q2R(x,y,z,w):
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
class R(Node):
    def __init__(s,out):
        super().__init__("dense_rec"); s.out=out; os.makedirs(out,exist_ok=True)
        s.tb=tf2_ros.Buffer(); s.tl=tf2_ros.TransformListener(s.tb,s)
        s.K=None; s.T_bc=None; s.od=[]; s.last=0; s.n=0
        s.create_subscription(CameraInfo,"/camera/depth/camera_info",lambda m: setattr(s,"K",np.array(m.k).reshape(3,3)),5)
        s.create_subscription(Odometry,"/icp/odom",s.on_odom,50)
        s.create_subscription(Image,"/camera/depth/image_raw",s.on_depth,5)
    def on_odom(s,m):
        p=m.pose.pose; t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        T=np.eye(4); T[:3,:3]=q2R(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w); T[:3,3]=[p.position.x,p.position.y,p.position.z]
        s.od.append((t,T)); s.od=s.od[-300:]
    def on_depth(s,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if t-s.last<0.2 or s.K is None or not s.od: return
        if s.T_bc is None:
            try:
                tr=s.tb.lookup_transform("base_link",m.header.frame_id,rclpy.time.Time()).transform
                T=np.eye(4); T[:3,:3]=q2R(tr.rotation.x,tr.rotation.y,tr.rotation.z,tr.rotation.w); T[:3,3]=[tr.translation.x,tr.translation.y,tr.translation.z]; s.T_bc=T
                np.save(os.path.join(s.out,"T_base_cam.npy"),T); np.save(os.path.join(s.out,"K.npy"),s.K)
            except Exception as e: return
        ts=[o[0] for o in s.od]; i=min(range(len(ts)),key=lambda j: abs(ts[j]-t))
        if abs(ts[i]-t)>0.05: return
        d=np.frombuffer(m.data,np.uint16).reshape(m.height,m.width)
        np.savez_compressed(os.path.join(s.out,f"f{s.n:04d}.npz"),depth=d,T_odom_base=s.od[i][1],t=t,dt=ts[i]-t)
        s.n+=1; s.last=t
        if s.n%10==0: s.get_logger().info(f"{s.n} frames")
rclpy.init(); n=R(sys.argv[1]); rclpy.spin(n)
