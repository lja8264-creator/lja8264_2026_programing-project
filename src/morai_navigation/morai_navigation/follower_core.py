"""Pure Pursuit migrated from linetrack1.py; no UDP or GUI dependencies."""
import math
import numpy as np

def angle_wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi

class Follower:
    def __init__(self, route, speed=5, wheelbase=2.7, max_steer=36.25, sign=-1, command_limit=1.):
        self.route=route;self.xy=route[:,:2]
        self.lengths=np.linalg.norm(np.diff(self.xy,axis=0),axis=1)
        self.arc=np.r_[0,np.cumsum(self.lengths)]
        self.progress=0.;self.speed=speed;self.wheelbase=wheelbase
        self.max_steer=math.radians(max_steer);self.sign=sign
        if not 0<command_limit<=1:raise ValueError('Invalid normalized steering limit')
        self.command_limit=command_limit
        self.started=False;self.done=False;self.fault=False;self.steer=0.
        self.reason='WAIT';self.target=self.xy[0].copy();self.cross_track=0.
        self.last_position=None

    def stop(self, reason):
        self.reason=reason
        return 0.,0.,True

    def command(self, pose, map_id, dt):
        if self.done:return self.stop('FINISHED')
        if self.fault:return self.stop('FAULT: reposition near route and restart')
        if map_id!=int(self.route[0,3]):return self.stop('WRONG MAP')
        if not self.started:
            # 처음 한 번만 전체 경로에서 방향이 맞는 최근접 선분에 진입한다.
            vectors=np.diff(self.xy,axis=0)
            t=np.clip(np.sum((pose[:2]-self.xy[:-1])*vectors,axis=1)
                      /self.lengths**2,0,1)
            projections=self.xy[:-1]+t[:,None]*vectors
            distance=np.linalg.norm(projections-pose[:2],axis=1)
            heading=np.arctan2(vectors[:,1],vectors[:,0])
            error=np.abs(angle_wrap(heading-pose[2]))
            candidates=np.flatnonzero((distance<=2)&(error<=math.radians(45)))
            if not len(candidates):
                if distance.min()>2:
                    return self.stop(f'ROUTE {distance.min():.1f}m away (need <=2m)')
                return self.stop('Align with route direction (within 45deg)')
            # 겹치는 구간은 방향도 비교하고, 동점이면 먼저 기록한 구간을 선택한다.
            scores=distance[candidates]+.5*error[candidates]
            index=int(candidates[np.argmin(scores)])
            self.progress=float(self.arc[index]+t[index]*self.lengths[index])
            self.target=projections[index].copy()
            self.started=True
        if self.last_position is not None:
            if np.linalg.norm(pose[:2]-self.last_position)>max(2,abs(pose[3])*dt+1):
                self.fault=True;return self.stop('Position jumped')
        self.last_position=pose[:2].copy()
        # 진행도 주변 선분만 탐색. 교차로에서 경로 뒤쪽 구간으로 건너뛰지 않는다.
        start=max(0,int(np.searchsorted(self.arc,self.progress))-2)
        limit=self.progress+max(2,abs(pose[3])*dt+1)
        end=min(len(self.lengths),int(np.searchsorted(self.arc,limit))+1)
        a=self.xy[start:end];v=self.xy[start+1:end+1]-a
        t=np.clip(np.sum((pose[:2]-a)*v,axis=1)/np.sum(v*v,axis=1),0,1)
        projections=a+t[:,None]*v
        distances=np.linalg.norm(projections-pose[:2],axis=1)
        j=int(np.argmin(distances));self.cross_track=float(distances[j])
        if self.cross_track>2.0:
            self.fault=True;return self.stop('Off route >2m')
        candidate=self.arc[start+j]+t[j]*self.lengths[start+j]
        self.progress=max(self.progress,min(candidate,limit))
        remaining=self.arc[-1]-self.progress
        if remaining<.65 and np.linalg.norm(self.xy[-1]-pose[:2])<.8:
            self.done=True;return self.stop('FINISHED')
        lookahead=max(2.,2.+abs(pose[3])*.8)
        target_s=min(self.arc[-1],self.progress+lookahead)
        self.target=np.array([np.interp(target_s,self.arc,self.xy[:,i]) for i in (0,1)])
        delta=self.target-pose[:2];c=math.cos(pose[2]);s=math.sin(pose[2])
        tx=c*delta[0]+s*delta[1];ty=-s*delta[0]+c*delta[1]
        if tx<=.1:
            self.fault=True;return self.stop('Target behind vehicle')
        alpha=math.atan2(2*self.wheelbase*ty,tx*tx+ty*ty)
        desired=float(np.clip(self.sign*alpha/self.max_steer,-self.command_limit,self.command_limit))
        self.steer=float(np.clip(desired,self.steer-.7*dt,self.steer+.7*dt))
        # 곡선과 종점 부근 감속. 마지막 구간에서 영구 정체하지 않도록 최저 0.8km/h.
        speed=min(self.speed/(1+3*abs(self.steer)),max(.8,remaining*1.5))
        self.reason='TRACK'
        return speed,self.steer,False
