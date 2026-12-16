import pytest
from parking_rl.morai_live import preflight_sample


def test_transient_sensor_gap_retries_before_any_ownership_or_drive():
    attempts=[];checked=[]
    def read():
        attempts.append(1)
        if len(attempts)<3:raise ValueError('INVALID_OR_STALE_LIDAR_SCAN')
        return ('real fresh sample',)
    assert preflight_sample(read,lambda:checked.append(1),lambda _:None)==('real fresh sample',)
    assert len(attempts)==3 and len(checked)==1


def test_permanent_map_error_and_changed_start_are_not_retried():
    def read():raise ValueError('MAP_FRAME_MISMATCH')
    with pytest.raises(ValueError,match='MAP_FRAME_MISMATCH'):
        preflight_sample(read,lambda:None,lambda _:None)
    def moved():raise ValueError('LIVE_START_CHANGED_REPLAN_REQUIRED')
    with pytest.raises(ValueError,match='LIVE_START_CHANGED'):
        preflight_sample(lambda:'valid',moved,lambda _:None)


def test_persistent_staleness_times_out_with_original_reason():
    def read():raise ValueError('Canonical obstacle input stale')
    times=iter([0.,1.,3.1])
    with pytest.raises(ValueError,match='PREFLIGHT_READINESS_TIMEOUT: Canonical'):
        preflight_sample(read,lambda:None,lambda _:None,clock=lambda:next(times))


def test_nested_real_lidar_staleness_recovers_but_geometry_faults_do_not():
    from parking_rl.morai_live import recoverable_observation_error
    assert recoverable_observation_error('Canonical obstacle input invalid: LIDAR INVALID: STALE_LIDAR')
    assert not recoverable_observation_error('Canonical obstacle input invalid: LIDAR INVALID: BAD_FRAME')
    assert not recoverable_observation_error('LIDAR INVALID: STALE_LIDAR_UNKNOWN')
