import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
import yaml
from parking_rl.env import ParkingEnv,load_config
from parking_rl.geometry import rotation
from parking_rl.morai_current_start import approach_planner,setup_outside_bay,run
from parking_rl.trial_core import TrialController

SPEC=Path('rear_parking/reports/ppo_setup_v1/catalog/angled_01/grid_0_1/connection_spec.yaml')


@pytest.fixture(scope='module')
def direct_report(tmp_path_factory):
    # Simulated entry state from an actually executed offline grid, not a new
    # MORAI observation or fabricated training/reward record.
    root=tmp_path_factory.mktemp('ppo_entry');spec=yaml.safe_load(SPEC.read_text())
    grid=json.loads(Path(spec['handoff_grid']).read_text());state=copy.deepcopy(grid['cases'][27]['state'])
    import parking_rl.morai_current_start as current
    original=current.snapshot_start
    current.snapshot_start=lambda snapshot,config:(copy.deepcopy(state),dict(scope='Unit-test simulated pose from measured offline grid; no MORAI command'))
    try:
        report=run(SPEC,'rear_parking/reports/morai_commissioning_v2/current_snapshot_002.json',root/'replay',paint_mode='penalize')
    finally:current.snapshot_start=original
    assert report['physical_connected_success'] and report['direct_ppo_entry']
    return root/'replay/report.json'


def test_algorithm_forbidden_from_entering_target_bay():
    spec=yaml.safe_load(SPEC.read_text());c=load_config(spec['scene_config']);bank=json.loads(Path(spec['bank']).read_text())
    env=ParkingEnv(c)
    try:
        env.reset(seed=1,options=dict(stage=1,bay_index=0,start_mode='curriculum'))
        planner=approach_planner(env,spec)
        assert not planner.valid([[0.,0.,0.]])[0]
        assert planner.valid([bank['local_pose']])[0]
    finally:env.close()


def test_direct_entry_never_uses_path_reference_and_ppo_executes_the_parking(direct_report):
    report=json.loads(direct_report.read_text());trace=json.loads(direct_report.with_name('trajectory.json').read_text())
    setup=[s for s in trace['steps'] if s['controller']=='setup'];ppo=[s for s in trace['steps'] if s['controller']=='ppo']
    assert report['setup_decisions']==2 and len(ppo)>10
    for s in setup:
        np.testing.assert_allclose([s['state'][k] for k in ['x','y','yaw']],[trace['initial'][k] for k in ['x','y','yaw']],atol=1e-9)
        np.testing.assert_array_equal(s['action'],[0.,0.])
    c=TrialController(direct_report,direct_report.with_name('trajectory.json'))
    try:
        def forbidden(*a,**k):raise AssertionError('Direct PPO entry must not use an algorithmic driving reference')
        c.reference.predict=forbidden;c.rear.predict=lambda obs:np.array([-.2,-.3],np.float32)
        assert c.decision(0.)['speed']==0.
        command=c.decision(.5)
        assert c.switched and command['speed']==pytest.approx(-.42)
        assert c.setup_decisions==1 and c.ppo_decisions==1 and c.rear.size==45
    finally:c.close()


def inputs(c,at_goal=False):
    s=c.env.state;xy=c.env.goal[:2] if at_goal else np.array([s.x,s.y]);yaw=(c.env.goal[2] if at_goal else s.yaw)+c.world_yaw
    world=xy@rotation(c.world_yaw).T+c.origin
    state=dict(header=dict(stamp=dict(sec=100,nanosec=0),frame_id='mgeo_local'),status=1,map_id=1,status_packet_length=245,
        pose=dict(position=dict(x=world[0],y=world[1]),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))),twist=dict(linear=dict(x=0.)))
    tel=dict(stamp_sec=100.,map_id=1,frame_id='mgeo_local',packet_length=245,gear=4,front_steer_angle_deg_raw=0.,length_m=4.47,width_m=1.82,wheelbase_m=2.7)
    return state,tel


def test_ppo_is_not_forced_to_follow_offline_prediction_but_setup_is(direct_report):
    c=TrialController(direct_report,direct_report.with_name('trajectory.json'))
    try:
        s,t=inputs(c);c.path[:,1]+=2.;c.switched=True
        c.observe(s,t,[],100.02,[.01,.01])
        c.switched=False
        with pytest.raises(ValueError,match='TRACKING_DEVIATION'):c.observe(s,t,[],100.02,[.01,.01])
    finally:c.close()


def test_only_ppo_may_enter_bay_and_boundary_guard_stays_enabled(direct_report):
    c=TrialController(direct_report,direct_report.with_name('trajectory.json'))
    try:
        s,t=inputs(c,at_goal=True)
        with pytest.raises(ValueError,match='SETUP_ENTERED'):c.observe(s,t,[],100.02,[.01,.01])
        c.switched=True;c.observe(s,t,[],100.02,[.01,.01])
        s['pose']['position']['x']+=100.
        with pytest.raises(ValueError,match='BODY_OUTSIDE'):c.observe(s,t,[],100.02,[.01,.01])
    finally:c.close()


def test_new_mode_keeps_braking_after_real_gear_ack_before_motion():
    from parking_rl.trial_core import GearGuard
    guard=GearGuard(post_ack_dwell_s=.5)
    assert guard.apply(0.,4,-.25,0.,0.)['stop']
    assert guard.apply(0.,4,-.25,0.,.6)['gear']==2
    assert guard.apply(0.,2,-.25,0.,.7)['reason']=='GEAR_SETTLING'
    assert guard.apply(0.,2,-.25,0.,1.1)['stop']
    ready=guard.apply(0.,2,-.25,0.,1.21)
    assert not ready['stop'] and ready['speed']==-.25


def test_discovery_unknown_name_is_resolved_from_graph_not_a_guessed_node():
    from types import SimpleNamespace
    from parking_rl.morai_live import sensor_publisher_name
    node=SimpleNamespace(get_publishers_info_by_topic=lambda t:[SimpleNamespace(node_name='_NODE_NAME_UNKNOWN_',node_namespace='_NODE_NAMESPACE_UNKNOWN_')],
        get_node_names_and_namespaces=lambda:[('real_lidar_42','/sensors'),('other','/')],
        get_publisher_names_and_types_by_node=lambda n,ns:[('/perception/lidar_obstacles',['vehicle_state_interface_msgs/msg/LidarObstacles'])] if n=='real_lidar_42' else [])
    assert sensor_publisher_name(node,'/perception/lidar_obstacles')=='/sensors/real_lidar_42'
    node.get_publishers_info_by_topic=lambda t:[object(),object()]
    with pytest.raises(ValueError,match='AMBIGUOUS'):sensor_publisher_name(node,'/perception/lidar_obstacles')


def test_deployment_cannot_change_speed_cap_without_entry_revalidation(direct_report,tmp_path):
    import shutil
    report=json.loads(direct_report.read_text());report['spec']['speed_cap_mps']=.25
    p=tmp_path/'report.json';p.write_text(json.dumps(report));shutil.copyfile(direct_report.with_name('plan.json'),tmp_path/'plan.json')
    with pytest.raises(ValueError,match='differs from tested PPO entry'):
        TrialController(p,direct_report.with_name('trajectory.json'))


def test_partial_or_invalid_entry_validation_cannot_be_advertised_as_54_cases(tmp_path):
    from parking_rl.morai_handoff_region import run as grid
    with pytest.raises(ValueError,match='max_failures'):
        grid(SPEC,tmp_path/'invalid',max_failures=0)
