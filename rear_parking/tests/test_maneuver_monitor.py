import pytest
from parking_rl.maneuver_monitor import decision,metrics
from parking_rl.maneuver_monitor import learning_rate_after_rejections,learning_rate_after_acceptance


BASE=dict(attempts=108,parallel_success=18,other_success=35,switches=232,ready_failures=2)


def test_more_success_cannot_hide_return_of_gear_cycles():
    r=decision(dict(BASE,parallel_success=22,switches=400),BASE,{})
    assert not r['retained'] and r['reasons']==['repeated_shifts']


def test_more_success_cannot_hide_missed_stops_or_family_regression():
    assert not decision(dict(BASE,parallel_success=25,ready_failures=3),BASE,{})['retained']
    assert not decision(dict(BASE,parallel_success=25,other_success=30),BASE,{})['retained']


def test_improvement_promotes_and_small_variation_does_not_replace_anchor():
    assert decision(dict(BASE,parallel_success=20,switches=220),BASE,{})['promote']
    r=decision(dict(BASE,other_success=34),BASE,{})
    assert r['retained'] and not r['promote']
    with pytest.raises(ValueError):decision(dict(BASE,attempts=100),BASE,{})


def test_only_clean_success_is_retained():
    rows=[dict(parking_style='parallel',reason='success',line_crossings=1,gear_switches=3,parking_ready_failure=False),
          dict(parking_style='ordinary',reason='timeout',line_crossings=0,gear_switches=15,parking_ready_failure=True)]
    assert metrics(rows)==dict(attempts=2,parallel_success=0,other_success=0,switches=18,ready_failures=1)


def test_backoff_is_bounded_and_opt_in():
    rule=dict(learning_rate_backoff=dict(after_rejections=2,factor=.5,minimum=3e-6))
    assert learning_rate_after_rejections(1e-5,1,rule)==1e-5
    assert learning_rate_after_rejections(1e-5,2,rule)==5e-6
    assert learning_rate_after_rejections(5e-6,2,rule)==3e-6
    assert learning_rate_after_rejections(3e-6,2,rule)==3e-6
    assert learning_rate_after_rejections(1e-5,20,{})==1e-5


def test_accepted_net_improvement_is_saved_without_cumulative_family_forgetting():
    rule=dict(reference_metrics=BASE)
    improved=dict(BASE,parallel_success=20,other_success=34,switches=225)
    assert decision(improved,BASE,rule)['promote']
    drift=dict(improved,parallel_success=23,other_success=33)
    verdict=decision(drift,improved,rule)
    assert not verdict['retained'] and 'other_success' in verdict['reasons']


def test_recovery_is_bounded_and_opt_in():
    rule=dict(learning_rate_recovery=dict(after_acceptances=3,factor=1.5,maximum=3e-5))
    assert learning_rate_after_acceptance(1e-5,2,rule)==1e-5
    assert learning_rate_after_acceptance(1e-5,3,rule)==pytest.approx(1.5e-5)
    assert learning_rate_after_acceptance(2.5e-5,3,rule)==3e-5
    assert learning_rate_after_acceptance(3e-5,3,rule)==3e-5
    assert learning_rate_after_acceptance(1e-5,10,{})==1e-5


def test_promote_switch_ratio_is_opt_in():
    cand=dict(BASE,parallel_success=19,switches=260)
    assert not decision(cand,BASE,{})['promote']
    assert decision(cand,BASE,dict(promote_switch_ratio=1.15))['promote']


def test_ignore_parallel_judges_rear_only_retention_and_promotion():
    anchor = dict(BASE, rear_switches=150, rear_ready_failures=0, ready_failures=0)
    cand_pass = dict(anchor, parallel_success=5, other_success=37, switches=350, rear_switches=152)
    verdict = decision(cand_pass, anchor, dict(ignore_parallel=True))
    assert verdict['retained'] and verdict['promote']
    cand_fail = dict(anchor, parallel_success=25, other_success=32, rear_switches=140)
    verdict_fail = decision(cand_fail, anchor, dict(ignore_parallel=True))
    assert not verdict_fail['retained'] and verdict_fail['reasons'] == ['other_success']
