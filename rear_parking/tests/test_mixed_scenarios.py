import copy
import numpy as np
from parking_rl.env import ParkingEnv
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.auto_train import promotion_passed
from parking_rl.learning import evaluate


def test_all_eight_workers_receive_their_assigned_category(config):
    c=copy.deepcopy(config);base=ParkingEnv(c);starts=[]
    try:
        for index in (0,1):
            base.reset(seed=31+index,options=dict(stage=1,bay_index=index))
            starts.append(dict(stage=1,bay_index=index,state=base.state.to_dict(),start_kind='ordinary'))
    finally:base.close()
    for name in ['full','entry','finish']:
        starts.append(dict(copy.deepcopy(starts[1]),start_kind=name))
    ids=[c['layout']['bays'][i]['id'] for i in (0,1)]
    buckets=[dict(name='ordinary',workers=2,target_ids=[ids[0]])]+[
        dict(name=name,workers=2,target_ids=[ids[1]],start_kinds=[name]) for name in ['full','entry','finish']]
    c['direct_ppo']=dict(training_starts=starts,scenario_worker_buckets=buckets)
    observed=[]
    for index in range(8):
        env=DirectParkingEnv(c)
        try:
            env.set_worker_index(index,8)
            for seed in [12,None,None]:
                env.reset(seed=seed)
                assert env.training_pool==buckets[index//2]['name']
                if index>=2:assert env.start_kind==buckets[index//2]['name']
            observed.append(env.training_pool)
        finally:env.close()
    assert observed==['ordinary','ordinary','full','full','entry','entry','finish','finish']


def test_good_average_cannot_hide_failed_full_parking_group():
    result=dict(aggregate=dict(success_rate=.9),stages={'3':dict(success_rate=.9)},
        task_groups=dict(ordinary=dict(success_rate=1.),full=dict(success_rate=0.),finish=dict(success_rate=1.)))
    auto=dict(promotion_success=.8,promotion_task_group_success=.8)
    assert not promotion_passed(result,True,True,auto)
    result['task_groups']['full']['success_rate']=.8
    assert promotion_passed(result,True,True,auto)


def test_evaluation_keeps_task_groups_separate(config):
    c=copy.deepcopy(config);c['simulation']['horizon']=.2
    cases=[dict(name='case_'+str(i),seed=i+7,stage=1,options={},task_group=group)
        for i,group in enumerate(['ordinary','full','entry','finish'])]
    result=evaluate(None,c,cases)
    assert set(result['task_groups'])=={'ordinary','full','entry','finish'}
    assert all(v['attempts']==1 for v in result['task_groups'].values())
    assert [r['task_group'] for r in result['episodes']]==['ordinary','full','entry','finish']
