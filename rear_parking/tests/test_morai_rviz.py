import math
import numpy as np
import pytest
from parking_rl.morai_rviz import BayPicker
from parking_rl.morai_targets import DEFAULT_CATALOG

@pytest.fixture(scope='module')
def picker():return BayPicker(DEFAULT_CATALOG)

@pytest.mark.parametrize('target',['angled_01','angled_03','angled_11'])
def test_click_maps_exact_polygon_to_validated_bay(picker,target):
    p=picker.polygons[target].centroid
    assert picker.pick(p.x,p.y,'mgeo_local')==target

@pytest.mark.parametrize('target',['angled_07','angled_08','angled_09'])
def test_failed_policy_grid_is_not_selectable_from_rviz(picker,target):
    p=picker.polygons[target].centroid
    with pytest.raises(ValueError,match='did not pass'):picker.pick(p.x,p.y,'mgeo_local')

def test_outside_wrong_frame_and_nonfinite_clicks_do_not_select_nearest(picker):
    with pytest.raises(ValueError,match='inside one'):picker.pick(0.,0.,'mgeo_local')
    p=picker.polygons['angled_03'].centroid
    with pytest.raises(ValueError,match='Fixed Frame'):picker.pick(p.x,p.y,'base_link')
    with pytest.raises(ValueError,match='coordinates'):picker.pick(float('nan'),p.y,'mgeo_local')


def test_rviz_active_job_is_serialized_and_cancel_signals_only_owned_parent(tmp_path,monkeypatch):
    rclpy=pytest.importorskip('rclpy')
    from geometry_msgs.msg import PoseStamped
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from parking_rl.morai_rviz import make_node
    import parking_rl.morai_live as live
    import parking_rl.morai_rviz as view
    import signal
    monkeypatch.setattr(live,'command_processes',lambda:{})
    children=[]
    class Child:
        def __init__(self,args,**kwargs):self.args=args;self.signals=[];self.returncode=None;children.append(self)
        def poll(self):return self.returncode
        def send_signal(self,sig):self.signals.append(sig)
        def wait(self,**kwargs):self.returncode=0;return 0
    monkeypatch.setattr(view.subprocess,'Popen',Child)
    rclpy.init();node=make_node(DEFAULT_CATALOG,tmp_path/'selector',active=True)
    try:
        state=CmdAndPoseVel();state.status=1;state.map_id=1;node.on_state(state)
        picker=BayPicker(DEFAULT_CATALOG);point=picker.polygons['angled_03'].centroid
        m=PoseStamped();m.header.frame_id='mgeo_local';m.header.stamp=node.get_clock().now().to_msg();m.pose.position.x=point.x;m.pose.position.y=point.y
        node.on_state(state)
        node.clicked(m.header,m.pose.position)
        assert node.selected=='angled_03' and len(children)==1 and node.phase=='capture'
        assert '--active' not in children[0].args  # A click cannot skip validation.
        point=picker.polygons['angled_01'].centroid;m.pose.position.x=point.x;m.pose.position.y=point.y
        node.on_state(state)
        node.clicked(m.header,m.pose.position)
        assert node.selected=='angled_03' and node.last_status=='BUSY' and len(children)==1
    finally:node.close();rclpy.shutdown()
    assert children[0].signals==[signal.SIGINT]


def test_rviz_rejects_external_parking_driver_without_launching_another(tmp_path,monkeypatch):
    rclpy=pytest.importorskip('rclpy')
    from geometry_msgs.msg import PoseStamped
    from parking_rl.morai_rviz import make_node
    import parking_rl.morai_live as live
    monkeypatch.setattr(live,'command_processes',lambda:{999:dict(cmdline=['python','-m','parking_rl.morai_live'])})
    rclpy.init();node=make_node(DEFAULT_CATALOG,tmp_path/'selector',pick_only=True)
    try:
        point=BayPicker(DEFAULT_CATALOG).polygons['angled_03'].centroid
        m=PoseStamped();m.header.frame_id='mgeo_local';m.header.stamp=node.get_clock().now().to_msg();m.pose.position.x=point.x;m.pose.position.y=point.y
        node.clicked(m.header,m.pose.position)
        assert node.child is None and node.selected is None and node.last_status=='BUSY'
    finally:node.close();rclpy.shutdown()


def test_click_on_shared_paint_boundary_is_not_assigned_to_either_neighbor(picker):
    polygon=picker.polygons['angled_01'];coordinates=list(polygon.exterior.coords)
    point=(np.array(coordinates[1])+np.array(coordinates[2]))/2
    with pytest.raises(ValueError,match='away from its boundary'):picker.pick(*point,'mgeo_local')


def test_new_request_clears_both_latched_route_roles(tmp_path,monkeypatch):
    rclpy=pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from geometry_msgs.msg import PoseStamped
    from parking_rl.morai_rviz import make_node
    import parking_rl.morai_live as live
    monkeypatch.setattr(live,'command_processes',lambda:{})
    rclpy.init();node=make_node(DEFAULT_CATALOG,tmp_path/'selector',pick_only=True)
    setup=[];ppo=[]
    try:
        node.path=SimpleNamespace(publish=setup.append)
        node.ppo_path=SimpleNamespace(publish=ppo.append)
        point=BayPicker(DEFAULT_CATALOG).polygons['angled_03'].centroid
        m=PoseStamped();m.header.frame_id='mgeo_local';m.header.stamp=node.get_clock().now().to_msg()
        m.pose.position.x=point.x;m.pose.position.y=point.y
        node.clicked(m.header,m.pose.position)
        assert node.selected=='angled_03'
        assert len(setup)==len(ppo)==1
        assert not setup[0].poses and not ppo[0].poses
        assert setup[0].header.frame_id==ppo[0].header.frame_id=='mgeo_local'
    finally:node.close();rclpy.shutdown()


def test_ppo_only_preview_cannot_launch_live_or_geometric_validation(tmp_path,monkeypatch):
    rclpy=pytest.importorskip('rclpy')
    from parking_rl.morai_rviz import make_node
    import parking_rl.morai_live as live
    from types import SimpleNamespace
    monkeypatch.setattr(live,'command_processes',lambda:{})
    with pytest.raises(ValueError,match='preview only'):
        make_node(DEFAULT_CATALOG,tmp_path/'rejected',active=True,ppo_only=True)
    rclpy.init();node=make_node(DEFAULT_CATALOG,tmp_path/'selector',ppo_only=True)
    try:
        node.selected='angled_04';node.job=tmp_path/'job';node.job.mkdir()
        node.phase='capture';node.child=SimpleNamespace(poll=lambda:0,returncode=0)
        node.logfile=(node.job/'capture.log').open('w');calls=[]
        node.spawn=lambda phase,args:calls.append((phase,args))
        node.poll()
        assert len(calls)==1 and calls[0][0]=='ppo_preview'
        assert 'parking_rl.direct_ppo' in calls[0][1]
        assert 'parking_rl.morai_target_select' not in calls[0][1]
        assert '--active' not in calls[0][1]
        assert node.mode=='ppo_only_preview'
    finally:node.close();rclpy.shutdown()


def test_ppo_active_runs_one_session_without_separate_prepare_or_shadow(tmp_path,monkeypatch):
    rclpy=pytest.importorskip('rclpy')
    from parking_rl.morai_rviz import make_node
    from types import SimpleNamespace
    rclpy.init();node=make_node(DEFAULT_CATALOG,tmp_path/'selector',ppo_active=True)
    calls=[]
    try:
        node.selected='angled_04';node.job=tmp_path/'job';node.job.mkdir()
        node.spawn=lambda phase,args:calls.append((phase,args))
        node.draw_path=lambda:None
        def complete(phase):
            node.phase=phase;node.child=SimpleNamespace(poll=lambda:0,returncode=0)
            node.logfile=(node.job/(phase+'.log')).open('w');node.poll()
        complete('capture')
        assert calls[-1][0]=='active' and 'parking_rl.direct_session' in calls[-1][1]
        assert '--active' in calls[-1][1]
        assert 'parking_rl.morai_target_select' not in calls[-1][1]
        assert len(calls)==1
        assert node.mode=='ppo_active'
    finally:node.close();rclpy.shutdown()
