import copy
import json
from collections import Counter
from pathlib import Path
import numpy as np
import pytest
from shapely.geometry import Polygon,mapping
from shapely.ops import unary_union
from parking_rl.map_catalog import closed_faces
from parking_rl.env import ParkingEnv,load_config
from parking_rl.drivable import DrivableRegion
from parking_rl.morai_rviz import BayPicker
from parking_rl.model import State,footprint

ROOT=Path('rear_parking/configs/ppo_map_catalog_v4')

@pytest.fixture(scope='module')
def config():return load_config(ROOT/'config.yaml')


def line(a,b):return dict(points=[a,b],width=.09,kind='parking_paint')


def test_area_is_not_divided_into_individual_bays_without_observed_divider():
    border=[line([0,0],[12,0]),line([12,0],[12,2.5]),line([12,2.5],[0,2.5]),line([0,2.5],[0,0])]
    faces,_=closed_faces(border);assert not faces
    faces,_=closed_faces(border+[line([6,.08],[6,2.42])])
    assert len(faces)==2 and all(5.9<b['depth']<6.1 for b,_ in faces)
    faces,_=closed_faces(border[:3]);assert not faces


def test_every_raw_map_record_is_preserved_and_duplicates_are_aliases(config):
    raw=json.loads(Path('src/morai_navigation/maps/katri/parking_space_set.json').read_text())
    cat=json.loads((ROOT/'catalog.json').read_text())
    assert len(cat['raw_records'])==len(raw)==38
    assert {r['map_id'] for r in cat['raw_records']}=={r['idx'] for r in raw}
    assert any(r['kind']=='individual_alias' for r in cat['raw_records'])
    assert any(r['kind']=='area_group' for r in cat['raw_records'])
    assert len({b['id'] for b in config['layout']['bays']})==cat['individual_bays']==53
    assert cat['selectable']==21 and cat['old_targets']==11


def test_old_geometry_and_ids_are_preserved(config):
    old=load_config('rear_parking/configs/ppo_boundary_v2/config.yaml')
    for before,after in zip(old['layout']['bays'],config['layout']['bays'][:11]):
        assert before['id']==after['id']
        np.testing.assert_allclose(before['polygon'],after['polygon'],atol=1e-9)
        assert before['yaw']==pytest.approx(after['yaw'])
    records=config['layout']['map_catalog']['records']
    assert sum(r.get('entry_kind')=='end_entry' for r in records)==6
    assert sum(r.get('entry_kind')=='side_entry' for r in records)==4


def test_new_targets_have_valid_goals_and_all_new_starts_are_outside(config):
    env=ParkingEnv(config);targets=config['direct_ppo']['target_ids']
    try:
        for index,b in enumerate(config['layout']['bays']):
            if b['id'] not in targets:continue
            goal=np.array([b['x'],b['y']])-np.array([[np.cos(b['yaw']),-np.sin(b['yaw'])],[np.sin(b['yaw']),np.cos(b['yaw'])]])@np.array([(env.c['front']-env.c['rear'])/2,0.])
            env.reset(options=dict(stage=3,bay_index=index,state=State(*goal,b['yaw'],gear=-1).to_dict()))
            assert env.success_geometry() and not env._outside()
        for row in config['direct_ppo']['training_starts']:
            env.reset(options=row);assert not env._outside()
            if not env.bay['id'].startswith('angled_'):
                assert Polygon(footprint(env.state,env.c)).disjoint(Polygon(env.bay['polygon']))
    finally:env.close()


def test_balanced_train_validation_and_held_out_cover_the_expanded_targets(config):
    train=config['direct_ppo']['training_starts']
    validation=[r['options'] for r in json.loads((ROOT/'validation.json').read_text())['cases']]
    held=[r['options'] for r in json.loads((ROOT/'held_out.json').read_text())['cases']]
    target_indices={i for i,b in enumerate(config['layout']['bays']) if b['id'] in config['direct_ppo']['target_ids']}
    assert Counter(r['bay_index'] for r in train)==dict.fromkeys(target_indices,16)
    assert Counter(r['bay_index'] for r in validation)==Counter(r['bay_index'] for r in held)==dict.fromkeys(target_indices,4)
    sig=lambda rows:{json.dumps(r['state'],sort_keys=True) for r in rows}
    assert not sig(train)&(sig(validation)|sig(held)) and not sig(validation)&sig(held)


def test_picker_can_select_new_bays_and_explains_blocked_reasons(config):
    picker=BayPicker.from_policy_config(ROOT/'config.yaml')
    for key in config['direct_ppo']['target_ids']:
        point=picker.polygons[key].centroid;assert picker.pick(point.x,point.y,picker.frame)==key
    for key in ['bay_12','bay_18','map_P000000']:
        point=picker.polygons[key].centroid
        with pytest.raises(ValueError,match=config['layout']['bays'][next(i for i,b in enumerate(config['layout']['bays']) if b['id']==key)]['catalog_reason']):
            picker.pick(point.x,point.y,picker.frame)
    covered=unary_union(list(picker.polygons.values()))
    open_groups=[p.difference(covered).buffer(-.2) for _,p in picker.groups]
    region=next(p for p in open_groups if not p.is_empty)
    point=region.representative_point()
    with pytest.raises(ValueError,match='개별 칸 경계'):picker.pick(point.x,point.y,picker.frame)


def test_unknown_group_remainder_is_never_treated_as_drivable():
    body=np.array([[3.8,-.2],[4.2,-.2],[4.2,.2],[3.8,.2]])
    target=dict(id='goal',polygon=[[-3,-1],[-1,-1],[-1,1],[-3,1]])
    unknown=Polygon([[3,-1],[5,-1],[5,1],[3,1]])
    c=dict(simulation=dict(exclude_other_bays=True,drivable_margin_m=.12),layout=dict(bays=[target],
        aisle_polygons=[[[-10,-10],[10,-10],[10,10],[-10,10]]],forbidden_regions=[dict(id='unknown_group',geometry=mapping(unknown))]))
    region=DrivableRegion(c,target)
    assert not region.covers(body) and region.forbidden_hits(body)==['unknown_group']


def test_unavailable_target_is_rejected_at_cli_boundary_before_actuation(config,tmp_path):
    from parking_rl.direct_live import prepare
    with pytest.raises(ValueError,match='Target unavailable.*map_P000000'):
        prepare(ROOT/'config.yaml',ROOT/'warm_start','unused.json','map_P000000',tmp_path/'trial')
    assert not (tmp_path/'trial').exists()


def test_warm_start_uses_the_previously_trained_61_input_policy(config):
    from parking_rl.learning import load_policy
    old,on=load_policy(config['direct_ppo']['source_bundle'],config);new,nn=load_policy(ROOT/'warm_start',config)
    try:
        for key,value in old.policy.state_dict().items():
            np.testing.assert_array_equal(value.numpy(),new.policy.state_dict()[key].numpy())
        np.testing.assert_array_equal(on.obs_rms.mean,nn.obs_rms.mean)
        np.testing.assert_array_equal(on.obs_rms.var,nn.obs_rms.var)
        assert on.obs_rms.count==nn.obs_rms.count
        assert new.observation_space.shape==(61,)
    finally:on.close();nn.close()


def test_wrong_frame_aisle_survey_is_rejected_without_changing_catalog(config,tmp_path):
    from parking_rl.map_catalog import build
    survey=tmp_path/'wrong.json';survey.write_text(json.dumps(dict(frame_id='wrong_frame',map_id=1,polygons=[[[0,0],[5,0],[5,5],[0,5]]])))
    with pytest.raises(ValueError,match='Aisle survey'):
        build(config['direct_ppo']['source_bundle'],tmp_path/'output',aisles_path=survey)
    assert not (tmp_path/'output').exists()


def test_builder_reproduces_catalog_with_confirmed_existing_aisle_survey(config,tmp_path):
    from parking_rl.map_catalog import build
    from parking_rl.geometry import rotation
    old=load_config('rear_parking/configs/ppo_boundary_v2/config.yaml');layout=old['layout']
    polygon=(np.array(layout['aisle_polygons'][0])@rotation(layout['world_yaw']).T+layout['world_origin']).tolist()
    survey=tmp_path/'confirmed.json';survey.write_text(json.dumps(dict(frame_id=layout['world_frame'],map_id=1,polygons=[polygon])))
    built=build(config['direct_ppo']['source_bundle'],tmp_path/'rebuilt',aisles_path=survey)
    assert set(built['direct_ppo']['target_ids'])==set(config['direct_ppo']['target_ids'])
    assert len(built['layout']['bays'])==len(config['layout']['bays'])
    assert (tmp_path/'rebuilt/warm_start/model.zip').exists()
    assert built['layout']['additional_aisle_survey']['sha256']


def test_triangle_correction_handles_every_unresolved_group_and_preserves_other_shapes():
    from shapely.geometry import MultiPolygon, Polygon, box, mapping, shape
    from parking_rl.map_corrections import correct_imported_layout, remove_triangular_fragments

    triangle = Polygon([(0,0),(0,1),(0,2),(2,0)])
    square = box(4,4,6,6)
    group = MultiPolygon([triangle, square])
    assert remove_triangular_fragments(group).equals(square)
    layout = dict(forbidden_regions=[dict(id=key,geometry=mapping(geom)) for key,geom in
                  [('unresolved_first',group),('unresolved_second',triangle),('surveyed',triangle)]])
    for _ in range(2):
        correct_imported_layout(layout)
        remaining = {r['id']:shape(r['geometry']) for r in layout['forbidden_regions']}
        assert set(remaining) == {'unresolved_first','surveyed'}
        assert remaining['unresolved_first'].equals(square) and remaining['surveyed'].equals(triangle)


def test_surveyed_openings_remain_drivable_across_the_clipped_tips(config):
    from parking_rl.aisle_starts import entrance
    from parking_rl.geometry import rotation
    from parking_rl.map_corrections import correct_imported_layout

    c = copy.deepcopy(config)
    layout = c['layout']
    correct_imported_layout(layout)
    count = len(layout['aisle_polygons'])
    correct_imported_layout(layout)
    assert len(layout['aisle_polygons']) == count
    for bay in layout['bays']:
        if bay['id'] not in {'angled_07', 'angled_08', 'angled_09', 'angled_10'}:
            continue
        region = DrivableRegion(c, bay)
        for offset in np.linspace(-1.5, 1.5, 31):
            xy = entrance(bay) + rotation(bay['yaw']) @ [offset, .024]
            body = footprint(State(*xy, bay['yaw'], gear=-1), c['vehicle'])
            assert region.covers(body, margin=0.), (bay['id'], offset)
        xy = entrance(bay) + rotation(bay['yaw']) @ [-1., 1.]
        assert not region.covers(footprint(State(*xy, bay['yaw']), c['vehicle']), margin=0.)
