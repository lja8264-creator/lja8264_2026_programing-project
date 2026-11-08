"""Bounded asynchronous geometry fitting; the caller still validates sensors.

No ROS, vehicle commands or mutable planner state is used by the worker.
Completed geometry is only a proposal, never an executable safety decision.
"""
from dataclasses import replace
import time
import numpy as np
from .turn_connector import fit_turn,bounded_curvature


def fit_preview_turn(reference,pose,road,cfg,station,horizon,settings,commitment=None):
    """Solve the nearby bend before optimizing a long cruising window.

    A 100m horizon can include several junctions and exhaust the solver budget
    on every retry. The checked connector can later append the raw reference;
    its initial optimization need only cover the next bend. Preserve the one
    worker budget and try the full window if the nearby fit is infeasible.
    """
    started=time.monotonic()
    if commitment is not None:
        xy=commitment['xy'];yaw=commitment['yaw'];stations=commitment['stations']
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
        current=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)))
        # Leave a checked lead-in while the worker runs; do not refit the
        # geometry underneath a moving car on each completed proposal.
        target=arc[-1]-20.
        nominal=int(np.searchsorted(arc,target))
        # Adjacent samples produce different spline knot phases. Try both
        # sides of the overlap boundary within the same total time budget.
        for anchor in (nominal,nominal-1,nominal+1):
            if not current<anchor<len(xy) or arc[anchor]-arc[current]<5.:continue
            remaining=settings.max_solve_s-(time.monotonic()-started)
            if remaining<=.05:return None
            entry=np.r_[xy[anchor],yaw[anchor],pose[3]]
            tail=fit_turn(reference,entry,road,cfg,float(stations[anchor]),min(horizon,20.),
                replace(settings,max_solve_s=remaining))
            if tail is not None:
                joined=dict(tail,xy=np.vstack([xy[:anchor],tail['xy']]),
                    yaw=np.r_[yaw[:anchor],tail['yaw']],stations=np.r_[stations[:anchor],tail['stations']],
                    max_deviation_m=max(commitment['max_deviation_m'],tail['max_deviation_m']))
                if bounded_curvature(joined['xy'],joined['yaw'],cfg.route_curvature_limit):return joined
        remaining=settings.max_solve_s-(time.monotonic()-started)
        if remaining<=.05:return None
        settings=replace(settings,max_solve_s=remaining)
        started=time.monotonic()
    nearby=min(horizon,35.)
    result=fit_turn(reference,pose,road,cfg,station,nearby,settings)
    if result is not None or nearby>=horizon:return result
    remaining=settings.max_solve_s-(time.monotonic()-started)
    if remaining<=.05:return None
    return fit_turn(reference,pose,road,cfg,station,horizon,
        replace(settings,max_solve_s=remaining))


class TurnFitJob:
    def __init__(self,executor):
        self.executor=executor;self.future=None;self.retry_at=-float('inf');self.error=None
        self.audit={}

    def poll(self,reference,pose,road,cfg,station,horizon,settings,now,commitment=None):
        result=None
        if self.future is not None and self.future.done():
            try:result=self.future.result();self.error=None
            except Exception as error:self.error=str(error)
            self.audit.update(completed_at=now,result_points=0 if result is None else len(result['xy']),
                result_end_station=None if result is None else float(result['stations'][-1]))
            # Retry backoff belongs to a failed solve. A successful finite
            # connector may already need its next extension while driving.
            self.future=None;self.retry_at=now if result is not None else now+settings.retry_s
        if result is None and self.future is None and now>=self.retry_at:
            self.error=None
            # Snapshot the entry and settings; a new mission gets a different
            # job object, so an old result cannot enter the new selector.
            args=(np.array(reference,copy=True),np.array(pose,copy=True),road,replace(cfg),station,horizon,settings)
            if commitment is not None:
                snapshot={k:v.copy() if isinstance(v,np.ndarray)else v for k,v in commitment.items()}
                args=(*args,snapshot)
            self.future=self.executor.submit(fit_preview_turn,*args)
            self.audit.update(submitted_at=now,station=float(station),horizon=float(horizon),
                commitment_points=0 if commitment is None else len(commitment['xy']))
        return result

    def close(self):
        if self.future is not None:self.future.cancel()
