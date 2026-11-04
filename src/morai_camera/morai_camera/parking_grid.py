"""Observed local free/occupied/unknown space for low-speed parking (SI)."""
from dataclasses import dataclass
import math
import cv2
import numpy as np


def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


@dataclass(frozen=True)
class ParkingVehicle:
    wheelbase: float=2.7
    front: float=3.58
    rear: float=.89
    half_width: float=.91
    max_steer: float=math.radians(36.25)
    margin: float=.15

    def validate(self):
        if (not np.isfinite([self.wheelbase,self.front,self.rear,self.half_width,self.max_steer,self.margin]).all()
                or min(self.wheelbase,self.front,self.rear,self.half_width)<=0 or
                not 0<self.max_steer<1.2 or not .05<=self.margin<=.5):
            raise ValueError('Invalid parking vehicle geometry')

    def footprint(self,pose):
        p=np.asarray(pose,float);m=self.margin
        body=np.array([[self.front+m,self.half_width+m],[self.front+m,-self.half_width-m],
                       [-self.rear-m,-self.half_width-m],[-self.rear-m,self.half_width+m]])
        return body@rotation(p[2]).T+p[:2]


class ParkingGrid:
    """0 free / 100 occupied / -1 unobserved; unknown is never drivable."""
    def __init__(self,data,origin,resolution,stamp,map_id,frame='mgeo_local'):
        self.data=np.asarray(data,np.int8)
        self.origin=np.asarray(origin,float);self.resolution=float(resolution)
        self.stamp=float(stamp);self.map_id=int(map_id);self.frame=frame
        if (self.data.ndim!=2 or max(self.data.shape)>800 or self.origin.shape!=(2,) or
                not np.isfinite(self.origin).all() or not .05<=self.resolution<=.5 or not math.isfinite(self.stamp)):
            raise ValueError('Invalid parking grid')

    def pixels(self,points):
        return np.floor((np.asarray(points)-self.origin)/self.resolution).astype(np.int32)

    def polygon_cells(self,polygon):
        p=self.pixels(polygon);lo=p.min(axis=0);hi=p.max(axis=0)
        if np.any(lo<0) or hi[0]>=self.data.shape[1] or hi[1]>=self.data.shape[0]:
            return None,None
        mask=np.zeros((hi[1]-lo[1]+1,hi[0]-lo[0]+1),np.uint8)
        cv2.fillConvexPoly(mask,p-lo,255)
        return self.data[lo[1]:hi[1]+1,lo[0]:hi[0]+1],mask>0

    def polygon_clear(self,polygon):
        cells,inside=self.polygon_cells(polygon)
        return cells is not None and bool(inside.any()) and bool(np.all(cells[inside]==0))

    def classify(self,polygon):
        cells,inside=self.polygon_cells(polygon)
        if cells is None or not inside.any():return 'UNKNOWN'
        values=cells[inside]
        if np.any(values==100):return 'OCCUPIED'
        return 'FREE' if np.mean(values==0)>=.98 else 'UNKNOWN'

    def fresh(self,now,map_id,frame):
        return self.map_id==map_id and self.frame==frame and 0<=now-self.stamp<=.5

    def pose_clear(self,pose,vehicle):
        return self.polygon_clear(vehicle.footprint(pose))

    def sweep_clear(self,poses,vehicle):
        previous=None
        for pose in poses:
            polygon=vehicle.footprint(pose)
            # Dense bicycle integration + a conservative hull between samples.
            hull=polygon if previous is None else cv2.convexHull(np.vstack((previous,polygon)).astype(np.float32)).reshape(-1,2)
            if not self.polygon_clear(hull):return False
            previous=polygon
        return True


def observed_grid(ground,obstacles,pose,sensor_xy,vehicle,stamp,map_id,frame='mgeo_local',resolution=.2,extent=40.):
    """Ray carving capped by the nearest observed obstacle in each azimuth bin.

    A fresh empty obstacle array alone never creates free space. Ground returns
    and ray visibility are required; occluded/unsampled regions remain unknown.
    """
    g=np.asarray(ground,float).reshape(-1,3);o=np.asarray(obstacles,float).reshape(-1,3)
    if len(g)<30 or not np.isfinite(g).all() or not np.isfinite(o).all():
        raise ValueError('Insufficient valid ground observations')
    size=round(extent/resolution);origin=np.asarray(pose[:2])-extent/2
    grid=ParkingGrid(np.full((size,size),-1,np.int8),origin,resolution,stamp,map_id,frame)
    r=rotation(pose[2]);sensor=np.asarray(sensor_xy,float)
    ground_dist=np.linalg.norm(g[:,:2]-sensor,axis=1);obstacle_dist=np.linalg.norm(o[:,:2]-sensor,axis=1)
    def bins(points):
        delta=points[:,:2]-sensor
        return np.mod(np.floor((np.arctan2(delta[:,1],delta[:,0])+np.pi)*720/(2*np.pi)).astype(int),720)
    far=np.zeros(720);near=np.full(720,np.inf)
    np.maximum.at(far,bins(g),ground_dist)
    if len(o):np.minimum.at(near,bins(o),obstacle_dist)
    starts=grid.pixels([sensor@r.T+pose[:2]])[0]
    free=np.zeros_like(grid.data,np.uint8)
    for i in np.flatnonzero(far>.5):
        distance=min(far[i],near[i]-.3,extent/2-1.)
        if distance<=.3:continue
        angle=(i+.5)*2*np.pi/720-np.pi
        end=sensor+distance*np.array([math.cos(angle),math.sin(angle)])
        pixel=grid.pixels([end@r.T+pose[:2]])[0]
        cv2.line(free,tuple(starts),tuple(pixel),255,1)
    grid.data[free>0]=0
    # The physical vehicle footprint is observed by its own state; clear only
    # that footprint, then let any external occupied cells override it below.
    cv2.fillConvexPoly(grid.data,grid.pixels(vehicle.footprint(pose)),0)
    if len(o):
        occupied=np.zeros_like(free)
        pixels=grid.pixels(o[:,:2]@r.T+pose[:2])
        good=(pixels[:,0]>=0)&(pixels[:,0]<size)&(pixels[:,1]>=0)&(pixels[:,1]<size)
        occupied[pixels[good,1],pixels[good,0]]=255
        occupied=cv2.dilate(occupied,np.ones((3,3),np.uint8))
        grid.data[occupied>0]=100
    return grid


def fit_ground(points,vehicle):
    """Estimate z=a*x+b*y+c from fresh nearby LiDAR returns; no map GT."""
    p=np.asarray(points,float).reshape(-1,3)
    body=(p[:,0]>-vehicle.rear-.1)&(p[:,0]<vehicle.front+.1)&(np.abs(p[:,1])<vehicle.half_width+.1)
    p=p[~body & (np.abs(p[:,0])<12) & (np.abs(p[:,1])<7) & (p[:,2]>-1.5)&(p[:,2]<.2)]
    if len(p)<80:raise ValueError('WAIT_GROUND_SUPPORT')
    p=p[::max(1,len(p)//1500)];rng=np.random.default_rng(17);best=None
    for _ in range(60):
        sample=p[rng.choice(len(p),3,replace=False)];a=np.column_stack((sample[:,:2],np.ones(3)))
        if abs(np.linalg.det(a))<.01:continue
        plane=np.linalg.solve(a,sample[:,2])
        if np.linalg.norm(plane[:2])>math.tan(math.radians(12)) or not -1.5<plane[2]<.2:continue
        residual=np.abs(p[:,:2]@plane[:2]+plane[2]-p[:,2]);inside=residual<.08
        if best is None or inside.sum()>best[0]:best=(int(inside.sum()),inside)
    if best is None or best[0]<80 or best[0]<len(p)*.25:raise ValueError('UNSUPPORTED_GROUND_PLANE')
    q=p[best[1]];plane=np.linalg.lstsq(np.column_stack((q[:,:2],np.ones(len(q)))),q[:,2],rcond=None)[0]
    return plane
