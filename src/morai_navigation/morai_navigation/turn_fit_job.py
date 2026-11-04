"""Bounded asynchronous geometry fitting; the caller still validates sensors.

No ROS, vehicle commands or mutable planner state is used by the worker.
Completed geometry is only a proposal, never an executable safety decision.
"""
from dataclasses import replace
import numpy as np
from .turn_connector import fit_turn


class TurnFitJob:
    def __init__(self,executor):
        self.executor=executor;self.future=None;self.retry_at=-float('inf');self.error=None

    def poll(self,reference,pose,road,cfg,station,horizon,settings,now):
        result=None
        if self.future is not None and self.future.done():
            try:result=self.future.result();self.error=None
            except Exception as error:self.error=str(error)
            self.future=None
            # A successful proposal can be behind a moving vehicle by the
            # time it is consumed. If fresh entry validation rejects it, do
            # not add a failure cooldown before fitting the current pose.
            self.retry_at=now if result is not None else now+settings.retry_s
        if result is None and self.future is None and now>=self.retry_at:
            self.error=None
            # Snapshot the entry and settings; a new mission gets a different
            # job object, so an old result cannot enter the new selector.
            self.future=self.executor.submit(fit_turn,np.array(reference,copy=True),np.array(pose,copy=True),
                road,replace(cfg),station,horizon,settings)
        return result

    def close(self):
        if self.future is not None:self.future.cancel()
