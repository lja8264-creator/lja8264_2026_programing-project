"""Regression: duplicate odometry wakes used to spend a full scan period."""
from types import SimpleNamespace

import pytest

import morai_lidar_perception.lidar_obstacle_detector as module


def run_schedule(monkeypatch,arrivals,keys,waits,invalid=False):
    clock=SimpleNamespace(now=0.,index=0,stopped=False)
    starts=[]
    class Requested:
        def wait(self,timeout):
            clock.now=max(clock.now,arrivals[clock.index]);return True
        def clear(self):pass
    class Stop:
        def is_set(self):return clock.stopped
        def wait(self,delay):clock.now+=delay;return False
        def set(self):clock.stopped=True
    node=SimpleNamespace(processing_stop=Stop(),processing_requested=Requested(),rate=10.,
                         processed_key=None,waiting_scans=0)
    def tick():
        i=clock.index;starts.append(clock.now)
        unchanged=node.processed_key==keys[i]
        node.processed_key=keys[i];node.waiting_scans+=waits[i]
        clock.now+=.03;clock.index+=1
        if clock.index==len(arrivals):clock.stopped=True
        return False if unchanged and not invalid else None
    node.tick=tick
    monkeypatch.setattr(module.time,'monotonic',lambda:clock.now)
    module.LidarObstacleDetector.processing_loop(node)
    return starts


def test_duplicate_wake_does_not_delay_next_new_scan_an_extra_period(monkeypatch):
    starts=run_schedule(monkeypatch,[0.,.04,.14],['scan1','scan1','scan2'],[0,0,0])
    assert starts==pytest.approx([0.,.1,.14])  # Previously [0, .1, .2].


def test_actual_scans_still_respect_configured_processing_rate(monkeypatch):
    starts=run_schedule(monkeypatch,[0.,.04,.14],['scan1','scan2','scan3'],[0,0,0])
    assert starts==pytest.approx([0.,.1,.2])


def test_waiting_for_pose_can_retry_on_next_pose_without_polling_budget(monkeypatch):
    starts=run_schedule(monkeypatch,[0.,.04,.08],[None,None,'scan1'],[1,1,0])
    assert starts==pytest.approx([0.,.04,.08])


def test_invalid_heartbeat_does_not_bypass_rate_limit(monkeypatch):
    starts=run_schedule(monkeypatch,[0.,.04,.14],[None,None,None],[0,0,0],invalid=True)
    assert starts==pytest.approx([0.,.1,.2])
