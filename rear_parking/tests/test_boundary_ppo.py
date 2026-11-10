import copy
import json
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.drivable import DrivableRegion
from parking_rl.learning import load_policy
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.direct_live import DirectTrialController
from parking_rl.model import State

ROOT=Path('rear_parking/configs/ppo_boundary_v2')


@pytest.fixture(scope='module')
def config():return load_config(ROOT/'config.yaml')


def square(x,y,r=.2):return np.array([[x-r,y-r],[x+r,y-r],[x+r,y+r],[x-r,y+r]])


def test_neighbour_is_forbidden_even_if_surveyed_aisle_overlaps_it():
    target=dict(id='target',polygon=square(0.,0.,1.).tolist())
    neighbour=dict(id='other',polygon=square(4.,0.,1.).tolist())
    c=dict(simulation=dict(drivable_margin_m=.02),layout=dict(bays=[target,neighbour],aisle_polygons=[square(0.,0.,10.).tolist()]))
    assert DrivableRegion(c,target).covers(square(4.,0.))
    c['simulation']['exclude_other_bays']=True;region=DrivableRegion(c,target)
    assert region.covers(square(0.,0.)) and not region.covers(square(4.,0.))
    assert region.forbidden_hits(square(4.,0.))==['other']


def test_all_bays_have_balanced_independent_whole_episode_starts(config):
    train=config['direct_ppo']['training_starts']
    valid=[c['options'] for c in json.loads((ROOT/'validation.json').read_text())['cases']]
    held=[c['options'] for c in json.loads((ROOT/'held_out.json').read_text())['cases']]
    assert Counter(r['bay_index'] for r in train)==dict.fromkeys(range(11),32)
    assert Counter(r['bay_index'] for r in valid)==Counter(r['bay_index'] for r in held)==dict.fromkeys(range(11),4)
    signatures=lambda rows:{json.dumps(r['state'],sort_keys=True) for r in rows}
    assert not signatures(train)&(signatures(valid)|signatures(held))
    assert not signatures(valid)&signatures(held)


def test_every_start_passes_same_full_body_and_neighbour_constraints(config):
    e=DirectParkingEnv(config)
    try:
        for options in config['direct_ppo']['training_starts']:
            obs,_=e.reset(options=options)
            assert obs.shape==(61,) and e.drivable.margin==.12 and not e._outside()
            assert len(e.drivable.forbidden_bays)==10
    finally:e.close()


def test_boundary_channels_change_without_changing_the_original_45_inputs(config):
    e=DirectParkingEnv(config)
    try:
        obs,_=e.reset(seed=42)
        # Alter only the supplied boundary observation in this unit test.
        e.drivable.segments=e.drivable.segments+1000.
        e.estimate=e.provider.read(e);changed=e.observation()
        np.testing.assert_array_equal(changed[:45],obs[:45])
        assert not np.array_equal(changed[45:],obs[45:])
    finally:e.close()


def test_command_cap_is_shared_and_does_not_claim_actual_speed_is_instant(config):
    e=DirectParkingEnv(config)
    try:
        e.reset(seed=42);e.step(np.array([0.,1.],np.float32))
        assert e.last_action[1]*e.c['max_speed']==pytest.approx(.25)
        assert e.sim['live_braking_map_padding_m']==0. and e.drivable.margin==.12
    finally:e.close()


def test_warm_start_preserves_the_trained_policy_and_adds_explicit_inputs(config):
    source=Path(config['direct_ppo']['source_bundle']);old_c=load_config(source/'config.yaml')
    old,old_norm=load_policy(source,old_c);new,new_norm=load_policy(ROOT/'warm_start',config)
    try:
        rng=np.random.default_rng(91);raw=rng.uniform(-1,1,(32,61)).astype(np.float32)
        before=old.predict(old_norm.normalize_obs(raw[:,:45].copy()),deterministic=True)[0]
        after=new.predict(new_norm.normalize_obs(raw.copy()),deterministic=True)[0]
        np.testing.assert_allclose(before,after,atol=2e-6)
        np.testing.assert_array_equal(old_norm.obs_rms.mean,new_norm.obs_rms.mean[:45])
        assert new.observation_space.shape==(61,)
    finally:old_norm.close();new_norm.close()
    with pytest.raises(ValueError,match='schema'):load_policy(source,config)


def test_live_braking_sweep_vetoes_other_bay_entry_without_following_a_path(config):
    c=DirectTrialController.__new__(DirectTrialController);c.c=config['vehicle']
    target=dict(id='target',polygon=square(-3.,0.,1.).tolist())
    other=dict(id='other',polygon=[[4.,-1.],[6.,-1.],[6.,1.],[4.,1.]])
    scene=dict(simulation=dict(drivable_margin_m=.12,exclude_other_bays=True),
        layout=dict(bays=[target,other],aisle_polygons=[square(0.,0.,10.).tolist()]))
    c.env=SimpleNamespace(state=State(),sim=dict(bounds=[-10,10,-10,10],live_braking_map_padding_m=0.),drivable=DrivableRegion(scene,target))
    assert not hasattr(c,'path')
    with pytest.raises(ValueError,match='OTHER_BAY_IN_BRAKING_SWEEP:other'):c.map_braking_clear(.25,0.,.1)


def test_all_configured_policy_bays_are_selectable_without_old_handoff_grids(config):
    from parking_rl.morai_rviz import BayPicker
    p=BayPicker.from_policy_config(ROOT/'config.yaml')
    assert set(p.specs)==set(config['direct_ppo']['target_ids'])
    for target in p.specs:
        point=p.polygons[target].centroid
        assert p.pick(point.x,point.y,p.frame)==target


def test_swept_training_stops_before_entering_other_bay_and_rejects_start_there(config):
    from shapely.geometry import Polygon
    from parking_rl.model import footprint
    c=copy.deepcopy(config);c['layout']['bays']=[
        dict(id='target',x=-4.,y=0.,yaw=0.,width=2.6,depth=5.2,polygon=[[-6.6,-1.3],[-1.4,-1.3],[-1.4,1.3],[-6.6,1.3]]),
        dict(id='other',x=5.5,y=0.,yaw=0.,width=2.,depth=3.,polygon=[[4.,-1.],[7.,-1.],[7.,1.],[4.,1.]])]
    c['layout']['aisle_polygons']=[square(0.,0.,10.).tolist()];c['layout']['obstacles']=[]
    c['simulation']['bounds']=[-10,10,-10,10]
    e=ParkingEnv(c)
    try:
        with pytest.raises(ValueError,match='invalid'):
            e.reset(options=dict(stage=3,bay_index=0,state=dict(x=4.5,y=0.,yaw=0.,gear=1)))
        e.reset(options=dict(stage=3,bay_index=0,state=dict(x=0.,y=0.,yaw=0.,gear=1)))
        for _ in range(30):
            _,_,term,trunc,info=e.step([0.,1.])
            assert Polygon(footprint(e.state,e.c)).disjoint(Polygon(c['layout']['bays'][1]['polygon']))
            if term or trunc:break
        assert term and not trunc and info['reason']=='out_of_bounds'
    finally:e.close()


@pytest.mark.parametrize('kwargs,expected',[({},'ppo_only_preview'),({'active':True},'ppo_active'),({'ppo_active':True},'ppo_active'),({'legacy_active':True},'legacy_active'),({'pick_only':True},'pick_only')])
def test_public_active_flag_cannot_accidentally_launch_old_path_follower(kwargs,expected):
    from parking_rl.morai_rviz import cli_mode
    assert cli_mode(**kwargs)==expected


def test_conflicting_legacy_and_ppo_flags_are_rejected():
    from parking_rl.morai_rviz import cli_mode
    with pytest.raises(ValueError):cli_mode(active=True,legacy_active=True)
    with pytest.raises(ValueError):cli_mode(active=True,ppo_only=True)


def test_every_target_goal_remains_physically_possible(config):
    e=ParkingEnv(config)
    try:
        for i in range(11):
            e.reset(options=config['direct_ppo']['training_starts'][i*32])
            e.state=State(*e.goal,gear=-1)
            assert not e._outside() and e.success_geometry()
    finally:e.close()


def test_runtime_cannot_silently_drop_boundary_inputs(config,tmp_path):
    from parking_rl.direct_live import prepare
    with pytest.raises(ValueError,match='required boundary observations'):
        prepare(ROOT/'config.yaml',config['direct_ppo']['source_bundle'],
            'rear_parking/reports/ppo_direct_v1_snapshot.json','angled_04',tmp_path/'wrong_policy')


def test_runtime_cannot_change_speed_cap_without_matching_training(tmp_path):
    from parking_rl.direct_live import prepare
    with pytest.raises(ValueError,match='speed cap differs'):
        prepare(ROOT/'config.yaml',ROOT/'warm_start','rear_parking/reports/ppo_direct_v1_snapshot.json',
            'angled_04',tmp_path/'wrong_cap',speed_cap=.15)


def test_retention_rejects_aggregate_gain_that_forgets_one_bay():
    from parking_rl.boundary_ppo import retained
    b=dict(targets={key:dict(attempts=4,clean_success_rate=.5,line_violation_rate=0.,collision_rate=0.) for key in ['a','b']})
    candidate=copy.deepcopy(b);candidate['targets']['a']['clean_success_rate']=.25;candidate['targets']['b']['clean_success_rate']=1.
    assert not retained(candidate,b)
    candidate=copy.deepcopy(b);candidate['targets']['a']['clean_success_rate']=.75
    assert retained(candidate,b)
    candidate['targets']['b']['line_violation_rate']=.25
    assert not retained(candidate,b)
    candidate=copy.deepcopy(b);candidate['targets']['a']['collision_rate']=.25
    assert not retained(candidate,b)


def test_selected_policy_is_real_retained_checkpoint_and_hash_checked(config,tmp_path):
    from parking_rl.boundary_ppo import select,retained
    from parking_rl.direct_ppo import latest_bundle
    actual=Path('rear_parking/runs/parking_boundary_ppo_v2').resolve()
    rows=json.loads((actual/'validation.json').read_text())
    (tmp_path/'validation.json').write_text(json.dumps(rows))
    for row in rows:
        name='checkpoint_'+str(row['timesteps'])
        if (actual/name/'metadata.json').exists():(tmp_path/name).symlink_to(actual/name,target_is_directory=True)
    baseline_path=Path('rear_parking/reports/ppo_boundary_v2_baseline/evaluation.json')
    baseline=json.loads(baseline_path.read_text());chosen=select(tmp_path,baseline_path,ROOT/'config.yaml')
    assert latest_bundle(tmp_path)==Path(chosen['bundle'])
    matching=[r for r in rows if r['timesteps']==chosen['timesteps']]
    assert not matching or retained(matching[0],baseline)
    chosen['sha256']['config.yaml']='0'*64
    (tmp_path/'selected_policy.json').write_text(json.dumps(chosen))
    with pytest.raises(ValueError,match='Selected PPO checkpoint changed'):latest_bundle(tmp_path)
