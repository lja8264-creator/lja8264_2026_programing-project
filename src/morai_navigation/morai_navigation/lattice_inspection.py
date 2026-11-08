"""Stage 1: candidate geometry, occupancy classification and advisory selection.

No ROS, control command, mission lane change, or driving state machine.
Coordinates are map-frame metres, heading radians, velocity metres/second.
"""
from dataclasses import dataclass,replace
import math
import numpy as np
from .lattice_core import LatticeConfig,projection,vehicle_samples,wrap
from .lattice_geometry import frenet_curve
from .candidate_collision import candidate_obstacle_hits
from .candidate_display import line_contact_station,observed_outline


@dataclass
class InspectionConfig(LatticeConfig):
    polyline_local_paths: bool=False
    return_full_body_checks: bool=False
    global_entry_distance_m: float=.5
    global_entry_heading_rad: float=.25
    distance_candidate_selection_enabled: bool=False
    retain_avoidance_until_blocked: bool=False
    fast_global_return_enabled: bool=False
    distance_candidate_hysteresis_m: float=0.
    candidate_preferred_clearance_m: float=0.
    continuous_polygon_sweep: bool=True
    candidate_count: int=7
    candidate_spacing_m: float=1.3
    minimum_horizon_m: float=35.
    maximum_horizon_m: float=35.
    horizon_time_s: float=3.
    switch_improvement: float=.75

    def validate(self):
        if (not math.isfinite(self.global_entry_distance_m) or not .5<=self.global_entry_distance_m<=1.5
                or not math.isfinite(self.global_entry_heading_rad) or not .25<=self.global_entry_heading_rad<=.6):
            raise ValueError('Invalid global tracking entry tolerance')
        if type(self.polyline_local_paths) is not bool:raise ValueError('Polyline local path policy must be boolean')
        if type(self.return_full_body_checks) is not bool:raise ValueError('Return body policy must be boolean')
        if type(self.distance_candidate_selection_enabled) is not bool:raise ValueError('Distance candidate policy must be boolean')
        if type(self.retain_avoidance_until_blocked) is not bool:raise ValueError('Avoidance retention must be boolean')
        if type(self.fast_global_return_enabled) is not bool:raise ValueError('Fast global return must be boolean')
        if self.distance_candidate_selection_enabled and self.candidate_count!=7:raise ValueError('Distance candidate policy requires seven candidates')
        if not math.isfinite(self.distance_candidate_hysteresis_m) or not 0<=self.distance_candidate_hysteresis_m<.5:
            raise ValueError('Distance hysteresis must be 0..<0.5m')
        if not math.isfinite(self.candidate_preferred_clearance_m) or not 0<=self.candidate_preferred_clearance_m<=.5:
            raise ValueError('Candidate preferred clearance must be 0..0.5m')
        values=(self.candidate_spacing_m,self.minimum_horizon_m,self.maximum_horizon_m,self.horizon_time_s,
                self.transition,self.step,self.front,self.rear,self.half_width,self.max_curvature)
        if not all(math.isfinite(v) and v>0 for v in values):raise ValueError('Inspection geometry must be positive and finite')
        if not isinstance(self.candidate_count,int) or self.candidate_count<5 or self.candidate_count>21 or self.candidate_count%2!=1:
            raise ValueError('candidate_count must be odd, from 5 to 21')
        if self.minimum_horizon_m<3 or self.maximum_horizon_m<self.minimum_horizon_m or self.maximum_horizon_m>100:
            raise ValueError('Expected 3 <= minimum horizon <= maximum horizon <=100m')
        if self.step>.5 or self.step<.05:raise ValueError('sample step must be 0.05..0.5m')
        if not math.isfinite(self.margin) or self.margin<0 or not math.isfinite(self.switch_improvement) or self.switch_improvement<0:
            raise ValueError('Invalid safety margin or switch threshold')
        self.route_curvature_limit


def make_reference(pose,cfg,global_path=None,progress=None):
    """A temporary straight heading reference never becomes a destination route."""
    horizon=float(np.clip(abs(pose[3])*cfg.horizon_time_s,cfg.minimum_horizon_m,cfg.maximum_horizon_m))
    station=0.;lateral=0.;heading=float(pose[2]);source='TEMPORARY_HEADING'
    if global_path is not None:
        reference=np.asarray(global_path,float)
        if reference.ndim!=2 or reference.shape[1]!=2 or not np.isfinite(reference).all():raise ValueError('Invalid global path')
        station,lateral,heading,arc=projection(reference,pose,progress,forward_window=max(12.,2*abs(pose[3])+5.))
        horizon=min(horizon,float(arc[-1]-station));source='GLOBAL_PATH'
        if horizon<.5:raise ValueError('Global path endpoint reached or too short')
        samples=np.r_[np.arange(0.,horizon,cfg.step),horizon]
        positions=np.column_stack([np.interp(station+samples,arc,reference[:,i]) for i in (0,1)])
        tangent=np.gradient(reference,axis=0);yaw=np.unwrap(np.arctan2(tangent[:,1],tangent[:,0]))
        angles=np.interp(station+samples,arc,yaw)
    else:
        samples=np.r_[np.arange(0.,horizon,cfg.step),horizon]
        positions=pose[:2]+samples[:,None]*np.array([math.cos(heading),math.sin(heading)])
        angles=np.full(len(samples),heading)
    return dict(source=source,samples=samples,xy=positions,yaw=angles,station=station,
                lateral=lateral,heading=heading,horizon_m=horizon)


def resample_curve(xy,step):
    lengths=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    if len(lengths)<2 or np.any(lengths<1e-8):raise ValueError('Degenerate candidate')
    arc=np.r_[0.,np.cumsum(lengths)]
    samples=np.linspace(0.,arc[-1],int(np.ceil(arc[-1]/step))+1)
    points=np.column_stack([np.interp(samples,arc,xy[:,i]) for i in (0,1)])
    yaw=np.unwrap(np.arctan2(np.gradient(points[:,1]),np.gradient(points[:,0])))
    return points,yaw,samples


def clearance_lower_bound(xy,yaw,obstacles,cfg):
    """Present-time OBB separation lower bound, for ranking only, never safety."""
    if not obstacles:return float('inf')
    forward=np.column_stack([np.cos(yaw),np.sin(yaw)]);left=np.column_stack([-forward[:,1],forward[:,0]])
    center=xy+forward*((cfg.front-cfg.rear)/2)
    e0=(cfg.front+cfg.rear)/2+cfg.margin;e1=cfg.half_width+cfg.margin
    minimum=float('inf')
    for ob in obstacles:
        a=ob['yaw'];u=np.array([math.cos(a),math.sin(a)]);v=np.array([-u[1],u[0]])
        half=np.asarray(ob['size'])[:2]/2+max(0.,ob.get('extra_padding',0.));delta=center-np.asarray(ob['center'])[:2]
        gaps=[]
        for axis in (forward,left,np.broadcast_to(u,forward.shape),np.broadcast_to(v,forward.shape)):
            extent=e0*np.abs(np.sum(forward*axis,axis=1))+e1*np.abs(np.sum(left*axis,axis=1))
            extent+=half[0]*np.abs(axis@u)+half[1]*np.abs(axis@v)
            gaps.append(np.abs(np.sum(delta*axis,axis=1))-extent)
        minimum=min(minimum,float(np.maximum(0.,np.max(gaps,axis=0)).min()))
    return minimum


def inspect_candidates(pose,obstacles,cfg=None,global_path=None,road=None,previous_selected=None,
                       progress=None,input_error=None,reference_source=None):
    cfg=cfg or InspectionConfig();cfg.validate();pose=np.asarray(pose,float)
    if pose.shape!=(4,) or not np.isfinite(pose).all():raise ValueError('Invalid vehicle pose/velocity')
    reference_error=None
    reference_error_kind='MAP_LOCAL_UNUSABLE' if reference_source=='MAP_LOCAL' else 'GLOBAL_PATH_UNUSABLE'
    try:reference=make_reference(pose,cfg,global_path,progress)
    except ValueError as error:
        reference=make_reference(pose,cfg);reference['source']=reference_error_kind;reference_error=str(error)
    if reference_error is None and reference_source is not None:reference['source']=reference_source
    if input_error or reference_error:
        return dict(reference=reference,paths=[],selected_index=None,selection_reason=input_error or reference_error,
                    status='INPUT_UNAVAILABLE' if input_error else 'REFERENCE_UNAVAILABLE',input_valid=False,
                    avoidance_required=False,avoidance_available=False,candidate_available=False,safe_path_exists=False,
                    road_check_performed=False,validation_complete=False,selection_provisional=False)
    count=cfg.candidate_count;center=count//2;offsets=(np.arange(count)-center)*cfg.candidate_spacing_m
    transition=min(cfg.transition,reference['horizon_m'])
    reference_curvature=float(np.gradient(reference['yaw'],reference['samples'])[0])
    slope=math.tan(float(wrap(pose[2]-reference['heading'])))*(1-reference_curvature*reference['lateral'])
    current_hits=np.zeros(len(obstacles),bool)
    paths=[]
    for index,offset in enumerate(offsets):
        xy=frenet_curve(reference['samples'],reference['xy'],reference['yaw'],reference['lateral'],slope,offset,transition)
        xy[0]=pose[:2]
        degenerate=False
        try:xy,yaw,arc=resample_curve(xy,cfg.step)
        except ValueError:
            degenerate=True
            xy=pose[:2]+np.linspace(0.,.2,3)[:,None]*np.array([math.cos(pose[2]),math.sin(pose[2])])
            yaw=np.full(3,pose[2]);arc=np.linspace(0.,.2,3)
        curvature=float(np.max(np.abs(np.gradient(yaw,arc))))
        # Any point between samples is within ds/2 + body_radius*d_yaw/2
        # of a sampled body. Preserve the existing shared collision buffer too.
        radius=math.hypot(max(cfg.front,cfg.rear),cfg.half_width)
        sweep=.5*(float(np.max(np.diff(arc)))+radius*float(np.max(np.abs(np.diff(yaw)))))
        collision_cfg=replace(cfg,step=max(cfg.step,sweep))
        hits,initial,sample_hits=candidate_obstacle_hits(xy,yaw,pose,obstacles,collision_cfg,return_mask=True)
        body_hits=hits.copy()
        if cfg.polyline_local_paths:
            contacts=[line_contact_station(xy,observed_outline(o)) for o in obstacles]
            hits=np.array([distance is not None for distance in contacts],dtype=bool)
            sample_hits=np.zeros(len(xy),bool)
            for distance in contacts:
                if distance is not None:sample_hits[min(len(xy)-1,int(np.searchsorted(arc,distance)))]=True
        current_hits|=initial
        collision=bool(hits.any());blocking_ids=[int(obstacles[i].get('id',i)) for i in np.flatnonzero(hits)]
        geometry=(not degenerate and abs(float(wrap(yaw[0]-pose[2])))<=.25 and curvature<=min(cfg.max_curvature,cfg.route_curvature_limit))
        onroad=None
        reasons=[]
        if input_error:reasons.append(input_error)
        if reference_error:reasons.append(reference_error_kind+': '+reference_error)
        if collision:reasons.append('OBSTACLE_COLLISION')
        clearance=float('inf')
        score=abs(float(offset))+.25*abs(float(offset-reference['lateral']))+2*curvature
        if math.isfinite(clearance):score+=.5/(clearance+.5)
        if previous_selected is not None:score+=.25*abs(index-previous_selected)*cfg.candidate_spacing_m
        paths.append(dict(index=index,offset_m=float(offset),xy=xy,yaw=yaw,valid=not collision,
                          body_sweep_blocked=bool(body_hits.any()),
                          body_sweep_blocking_ids=[int(obstacles[i].get('id',i)) for i in np.flatnonzero(body_hits)],
                          obstacle_blocked=bool(collision),road_valid=onroad,geometry_valid=bool(geometry),
                          reasons=reasons,curvature_max=curvature,clearance_lower_bound_m=clearance,
                          score=score,sweep_padding_m=collision_cfg.step,blocking_obstacle_ids=blocking_ids,
                          first_collision_distance_m=float(arc[np.flatnonzero(sample_hits)[0]]) if sample_hits.any() else None,
                          initial_overlap_obstacle_ids=[int(obstacles[i].get('id',i)) for i in np.flatnonzero(initial)]))
    obstacle_conflict=any(p['obstacle_blocked'] for p in paths)
    for path in paths:path['state']='RED' if path['obstacle_blocked'] else 'YELLOW'
    valid=[p for p in paths if p['valid']];selected=None
    if paths[center]['valid']:selected=center;reason='CENTER_CLEAR: prefer reference candidate'
    elif valid:
        best=min(valid,key=lambda p:(p['score'],abs(p['offset_m']),p['index']))
        previous=next((p for p in valid if p['index']==previous_selected),None)
        if previous is not None and previous['score']<=best['score']+cfg.switch_improvement:
            selected=previous['index'];reason='KEEP_SAFE_CANDIDATE: improvement below switch threshold'
        else:selected=best['index'];reason='LOWEST_SAFE_COST: offset, movement, curvature, clearance and continuity'
    else:reason='No candidate passes the performed checks'
    avoidance_required=paths[center]['obstacle_blocked']
    if selected is not None and selected!=center and avoidance_required:paths[selected]['state']='BLUE'
    status='NO_SAFE_PATH' if not valid else 'AVOIDANCE_SELECTED' if avoidance_required else 'NORMAL'
    if status=='NORMAL' and current_hits.any():status='CURRENT_AREA_WARNING'
    return dict(reference=reference,paths=paths,selected_index=selected,selection_reason=reason,
                status=status,input_valid=input_error is None and reference_error is None,
                avoidance_required=avoidance_required,avoidance_available=bool(valid and avoidance_required),
                candidate_available=bool(valid),safe_path_exists=bool(valid),
                selection_provisional=False,road_check_performed=False,validation_complete=input_error is None,
                classification_basis='POLYLINE_OBSERVED_OUTLINE_CONTACT' if cfg.polyline_local_paths else 'DETECTED_OBSTACLE_OCCUPANCY_ONLY',
                candidate_collision_scope='NEW_SWEPT_AREA_OUTSIDE_CURRENT_FOOTPRINT',
                current_occupancy_warning=bool(current_hits.any()),
                current_occupancy_obstacle_ids=[int(obstacles[i].get('id',i)) for i in np.flatnonzero(current_hits)],
                motion_check='LATEST_DETECTED_OCCUPANCY_EACH_FRAME',motion_prediction_horizon_s=0.)
