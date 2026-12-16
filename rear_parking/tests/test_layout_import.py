import json
import math
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import load_config,ParkingEnv
from parking_rl.geometry import box,contained,rotation
from parking_rl.layout_import import import_nearby,measure_bay,scenario_manifest
from parking_rl.model import State,footprint


ROOT=Path(__file__).resolve().parents[2]


def test_reject_mapped_region_as_single_bay():
    area=[[0,0],[15,0],[15,5],[0,5]]
    with pytest.raises(ValueError):measure_bay(area,'area','map',[20,0],nominal=[2.5,5])
    with pytest.raises(ValueError):measure_bay([[0,0],[5,0],[4,3],[0,2]],'skew','map',[8,0])


def test_map_polygons_transform_and_bay_dimensions(tmp_path):
    config=load_config(ROOT/'rear_parking/configs/example.yaml')
    # Immutable test pose; refreshing the user's live report must not change this test.
    pose_report=tmp_path/'pose.json'
    pose_report.write_text(json.dumps({'latest':{'/vehicle/state':dict(status=1,frame='mgeo_local',age_s=.01,
                     pose=[19.828733444213867,1052.5711669921875,0.]),'/vehicle/parking_telemetry':dict(map_id=1)}}))
    new,audit=import_nearby(config,ROOT/'src/morai_navigation/maps/katri/parking_space_set.json',
            ROOT/'config/topdown_parking_lines.json',pose_report)
    assert audit['target_id']=='angled_01' and audit['source']=='MAP_REGISTERED_USER_TRACE'
    assert config['layout']['bays'][0]['width']==2.8
    assert new['layout']['occupancy_source']=='UNKNOWN_NOT_INFERRED_FROM_MAP'
    first=new['layout']['bays'][0]
    assert 2.4<first['width']<2.6 and 5.<first['depth']<5.2
    traced=json.loads((ROOT/'config/topdown_parking_lines.json').read_text())
    source={b['id']:np.array(b['polygon']) for b in traced['selectable_bays']}
    origin=np.array(audit['world_origin']);r=rotation(audit['world_yaw'])
    for bay in new['layout']['bays']:
        assert np.allclose(np.array(bay['polygon'])@r.T+origin,source[bay['id']],atol=1e-9)
    # Imported spacing/depth stagger is retained, never invented equal intervals.
    assert abs(new['layout']['bays'][1]['x'])>1.


def test_polygon_success_does_not_use_enclosing_rectangle():
    bay=dict(x=0.,y=0.,yaw=0.,depth=5.,width=3.,polygon=[[-2.5,-1.5],[2.5,-1.5],[2.5,1.],[ -2.5,1.5]])
    point_box=np.array([[2.3,1.15],[2.4,1.15],[2.4,1.25],[2.3,1.25]])
    rectangle={k:v for k,v in bay.items() if k!='polygon'}
    assert contained(point_box,rectangle)
    assert not contained(point_box,bay)
    assert not contained(point_box,dict(bay,polygon=bay['polygon'][::-1]))


def test_new_default_valid_starts_scenarios_and_success():
    c=load_config(ROOT/'rear_parking/configs/default.yaml');env=ParkingEnv(c)
    for split in ('validation','held_out'):
        for row in scenario_manifest(c,split)['cases']:
            obs,_=env.reset(seed=row['seed'],options=row['options']|{'stage':row['stage']})
            assert env.observation_space.contains(obs) and not env._collision()
    for index,bay in enumerate(c['layout']['bays']):
        env.reset(seed=5,options={'bay_index':index,'state':dict(x=bay['x']-1.345*math.cos(bay['yaw']),
                        y=bay['y']-1.345*math.sin(bay['yaw']),yaw=bay['yaw'],gear=-1)})
        assert env.success_geometry()
        for _ in range(6):_,_,terminated,_,info=env.step([0,0])
        assert terminated and info['is_success']
    env.close()


def test_synthetic_neighbor_vehicle_not_entire_bay_polygon():
    env=ParkingEnv(ROOT/'rear_parking/configs/default.yaml');env.reset(seed=8,options={'stage':4})
    assert env.obstacle_items and all('polygon' not in item for item in env.obstacle_items)
    for item in env.obstacle_items:
        assert np.linalg.norm(box(item)[0]-box(item)[1])==pytest.approx(4.5)
