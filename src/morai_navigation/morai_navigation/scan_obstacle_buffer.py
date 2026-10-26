"""Fresh scan-time world occupancy for inspection when display tracking is late."""
import math
import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer
from scipy.spatial.transform import Rotation
from .lattice_core import observed_footprint
from morai_common.occupancy import stamp_seconds


class ScanObstacleBuffer:
    def __init__(self,frame='mgeo_local',base='base_link'):
        self.frame=frame;self.base=base;self.buffer=Buffer(cache_time=Duration(seconds=3.));self.last=None;self.gaps=[]

    def clear(self):self.buffer.clear();self.last=None;self.gaps=[]

    def add_pose(self,msg):
        if msg.header.frame_id!=self.frame or msg.child_frame_id!=self.base:return
        t=stamp_seconds(msg.header.stamp);p=msg.pose.pose.position;q=msg.pose.pose.orientation
        if not np.isfinite([p.x,p.y,p.z,q.x,q.y,q.z,q.w]).all():return
        norm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if norm<1e-6:return
        if self.last is not None:
            if t<self.last:self.clear()
            elif t-self.last>.3:self.gaps.append((self.last,t))
        self.last=t;self.gaps=[gap for gap in self.gaps if t-gap[1]<3.]
        tf=TransformStamped();tf.header=msg.header;tf.child_frame_id=self.base
        tf.transform.translation.x=p.x;tf.transform.translation.y=p.y;tf.transform.translation.z=p.z
        tf.transform.rotation.x=q.x/norm;tf.transform.rotation.y=q.y/norm;tf.transform.rotation.z=q.z/norm;tf.transform.rotation.w=q.w/norm
        self.buffer.set_transform(tf,'inspection_odometry')

    def decode(self,msg,now,max_age=.5):
        t=stamp_seconds(msg.header.stamp)
        if not msg.valid:raise ValueError('Raw obstacle input invalid: '+msg.status)
        if msg.header.frame_id!=self.base:raise ValueError('Raw obstacle frame mismatch')
        if not 0<=now-t<=max_age:raise ValueError('Raw obstacle input stale')
        if len(msg.objects)>100:raise ValueError('Raw obstacle overload')
        if any(a<t<b for a,b in self.gaps):raise ValueError('Pose telemetry gap at scan time')
        tf=self.buffer.lookup_transform(self.frame,self.base,Time.from_msg(msg.header.stamp));q=tf.transform.rotation;p=tf.transform.translation
        rotation=Rotation.from_quat([q.x,q.y,q.z,q.w]);objects=[]
        for item in msg.objects:
            c=item.center;s=item.size;q=item.orientation
            if not np.isfinite([c.x,c.y,c.z,s.x,s.y,s.z,q.x,q.y,q.z,q.w]).all() or min(s.x,s.y,s.z)<0:raise ValueError('Invalid raw obstacle geometry')
            if q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<1e-8:raise ValueError('Invalid raw obstacle orientation')
            orientation=Rotation.from_quat([q.x,q.y,q.z,q.w])
            if len(item.support_points)>=2:points=np.array([[v.x,v.y,v.z] for v in item.support_points])
            else:
                points=np.array([[x,y,z] for x in (-s.x/2,s.x/2) for y in (-s.y/2,s.y/2) for z in (-s.z/2,s.z/2)])
                points=orientation.apply(points)+[c.x,c.y,c.z]
            if not np.isfinite(points).all():raise ValueError('Nonfinite raw obstacle support')
            world=rotation.apply(points)+[p.x,p.y,p.z]
            ob=observed_footprint(world,rotation.apply(orientation.apply([1.,0.,0.])))
            ob.update(id=int(item.id),source_id=int(item.id),velocity=np.zeros(2),velocity_uncertainty=0.,
                      extra_padding=.35 if min(s.x,s.y)<.35 or s.z<.5 else .15,partial=s.z<.5)
            objects.append(ob)
        return objects
