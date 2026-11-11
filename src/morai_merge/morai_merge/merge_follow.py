"""Bumper-to-occupied-body gap speed target after entering the target lane."""
import math
import numpy as np


def merge_follow_target(target,pose,objects,cruise,*,gap_m=3.,front_m=3.5,width=3.5):
    at=target.project(pose[:2],unique=True);front=[]
    for ob in objects:
        if not ob.get('motion_verified')or ob.get('partial')or ob.get('coasting'):continue
        poly=np.asarray(ob['polygon']);center=poly.mean(axis=0);p=target.project(center,unique=True)
        if ob.get('height_m')is not None and abs(ob['height_m']-p.height)>2.5:continue
        normal=np.array([-math.sin(p.heading),math.cos(p.heading)])
        lateral=(poly-center)@normal+p.lateral
        if lateral.min()>width/2 or lateral.max()<-width/2:continue
        stations=[target.project(v,unique=True).station for v in poly]
        if max(stations)<=at.station:continue
        distance=min(stations)-at.station-front_m
        velocity=float(np.asarray(ob['velocity'])@np.array([math.cos(p.heading),math.sin(p.heading)]))
        if velocity<-.5:continue
        front.append((distance,ob['id'],max(0.,velocity)))
    if not front:return dict(active=True,target_gap_m=gap_m,lead_id=None,target_speed_mps=cruise)
    distance,ident,speed=min(front)
    feedback=speed+.7*(distance-gap_m)
    closing_cap=speed+math.sqrt(4.*max(0.,distance-gap_m))
    return dict(active=True,target_gap_m=gap_m,lead_id=ident,gap_m=distance,lead_speed_mps=speed,
        target_speed_mps=max(0.,min(cruise,feedback,closing_cap)))
