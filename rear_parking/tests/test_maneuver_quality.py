import math
from parking_rl.maneuver_quality import ManeuverQuality
from parking_rl.model import State


RULE=dict(position_tolerance_m=.18,yaw_tolerance_deg=1.,cycle_cost=1.,missed_stop_cost=4.,free_repeats=2)


def step(q, x, gear, yaw=0., **kw):
    return q.update(State(x=x,yaw=yaw,gear=gear),shifted=True,
                    ready_before=kw.get('ready_before',False),ready_after=kw.get('ready_after',False),success=kw.get('success',False))


def test_long_legs_returning_to_same_pose_are_charged_after_grace():
    q=ManeuverQuality(RULE)
    costs=[step(q, .6*(i%2), (-1)**i)['maneuver_cycle'] for i in range(10)]
    assert costs[:4] == [0.]*4
    assert costs[4:] == [-1.]*6


def test_genuine_heading_correction_and_spatial_progress_are_free():
    q=ManeuverQuality(RULE)
    for i in range(20):
        assert step(q,.6*(i%2),(-1)**i,yaw=math.radians(i*1.5))['maneuver_cycle']==0.
    q=ManeuverQuality(RULE)
    for i in range(20):
        assert step(q,i*.3,(-1)**i)['maneuver_cycle']==0.


def test_leaving_ready_pose_is_cost_only_and_braking_is_free():
    q=ManeuverQuality(RULE)
    assert step(q,0,-1,ready_before=True,ready_after=True)['missed_parking_stop']==0.
    assert step(q,0,-1,ready_before=True,ready_after=False)['missed_parking_stop']==-4.
    assert step(q,0,-1,ready_before=False,ready_after=True)['missed_parking_stop']==0.
    assert step(q,0,-1,ready_before=True,ready_after=False,success=True)['missed_parking_stop']==0.


def test_yaw_wrap_is_recognized_as_same_pose():
    q=ManeuverQuality(dict(RULE,free_repeats=0))
    step(q,0,-1,math.pi-.001)
    assert step(q,0,-1,-math.pi+.001)['maneuver_cycle']==-1.


def test_small_accumulating_pose_improvements_do_not_count_as_stuck_cycles():
    q=ManeuverQuality(RULE)
    for i in range(30):
        costs=q.update(State(x=.4*(i%2),gear=(-1)**i),shifted=True,ready_before=False,
            ready_after=False,success=False,pose_error=1.-i*.008)
        assert costs['maneuver_cycle']==0.
