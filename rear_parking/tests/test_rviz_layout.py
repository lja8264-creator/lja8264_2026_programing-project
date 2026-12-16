import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.geometry import rotation,contained
from parking_rl.model import State,footprint
from parking_rl.rviz_layout import read_paint,snap_polygon,attach_rviz,centered_clearance
from parking_rl.manual import ManualSession
from parking_rl.cli import replay


ROOT=Path(__file__).resolve().parents[2]
SNAPSHOT=ROOT/'rear_parking/reports/rviz_parking_snapshot.json'
TRACE=ROOT/'config/topdown_parking_lines.json'


def test_exact_rviz_metric_lines_and_widths():
    snapshot=json.loads(SNAPSHOT.read_text());lines=read_paint(snapshot)
    assert len(lines)==135 and all(line['width']==.09 for line in lines)
    config=load_config(ROOT/'rear_parking/configs/default.yaml');layout=config['layout']
    rotation_matrix=rotation(layout['world_yaw']);origin=np.array(layout['world_origin'])
    for stored,published in zip(layout['paint_lines'],lines):
        assert np.allclose(np.array(stored['points'])@rotation_matrix.T+origin,published['points'],atol=1e-9)
    _,audit=attach_rviz(config,SNAPSHOT,TRACE)
    assert audit['source_line_endpoint_max_error_m']==0.
    assert audit['physical_scale']==1.


def test_changed_rviz_geometry_is_not_silently_imported(tmp_path):
    snapshot=json.loads(SNAPSHOT.read_text())
    snapshot['topics']['/parking/paint_map'][0]['points'][0][0]+=.5
    p=tmp_path/'changed.json';p.write_text(json.dumps(snapshot))
    with pytest.raises(ValueError,match='differs from trace'):
        attach_rviz(load_config(ROOT/'rear_parking/configs/default.yaml'),p,TRACE)


def test_unsupported_or_unseen_paint_cannot_define_bay():
    with pytest.raises(ValueError):
        snap_polygon([[0,0],[5,0],[5,2.5],[0,2.5]],np.array([[[20,0],[25,0]],[[20,2.5],[25,2.5]]]))


def test_paint_inside_edge_used_for_success(config):
    bay=dict(id='test',x=0.,y=0.,yaw=0.,width=2.3,depth=5.,boundary_line_width=.1)
    config['layout']['bays']=[bay]
    env=ParkingEnv(config);env.reset(seed=1,options={'state':dict(x=-1.345,y=.18,gear=-1)})
    assert contained(footprint(env.state,env.c),bay,.04)
    assert not env.success_geometry()  # body overlaps the inner paint clearance
    env.state.y=0.;assert env.success_geometry()


def test_narrow_rviz_bay_preserves_vehicle_scale_and_replays(tmp_path,monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER','dummy');config=load_config(ROOT/'rear_parking/configs/default.yaml')
    s=ManualSession(config,1,tmp_path/'manual.json',bay_id='angled_09')
    try:
        s.reset();s.env.clock=SimpleNamespace(tick=lambda fps:None)
        assert s.env.bay['id']=='angled_09' and s.env.c['width']==1.82
        assert s.env.c['front']+s.env.c['rear']==pytest.approx(4.47)
        gap=centered_clearance(s.env.bay,s.env.c)
        assert gap['fully_inside_paint'] and gap['minimum_end_clearance_m']<.15
        s.paused=True;s.env.full_map_view=True;s.advance([0,1]);assert s.env.elapsed==0
        s.paused=False;s.advance([0,0]);s.save()
        s.next_bay();assert s.env.bay['id']=='angled_10'
    finally:s.env.close()
    # The newest saved recording belongs to the previous target, not the new one.
    result=replay(tmp_path/'manual.json',True)
    assert result['max_state_error']==0.
