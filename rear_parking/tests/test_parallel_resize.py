import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import load_config,ParkingEnv
from parking_rl.geometry import box,rotation
from parking_rl.learning import fingerprint
from parking_rl.model import footprint
from parking_rl.parallel_parking import resize_config
from parking_rl.parallel_resize import build

ROOT=Path(__file__).resolve().parents[1]


def source():return load_config(ROOT/'configs/auto_mixed_parallel_curriculum_v2.yaml')


def test_resize_rebuilds_all_shapes_preserves_vehicle_rviz_and_training():
    original=source();saved=copy.deepcopy(original);c=resize_config(original,5.5,2.2)
    assert original==saved and c['vehicle']==original['vehicle'] and c['reward']==original['reward']
    assert c['training']==original['training'] and fingerprint(c)==fingerprint(original)
    assert c['layout']['bays'][:11]==original['layout']['bays'][:11]
    for key in ['paint_lines','aisle_polygons','aisle_exclusions','obstacles','reference_bays']:
        assert len(c['layout'][key])==len(original['layout'][key])
    for bay in c['layout']['bays'][11:]:
        local=(box(bay)-[bay['x'],bay['y']])@rotation(bay['yaw'])
        assert np.ptp(local[:,0])==pytest.approx(5.5)
        assert np.ptp(local[:,1])==pytest.approx(2.2)
        assert 'curriculum_starts' not in bay
        obstacles=[o for o in c['layout']['obstacles'] if o.get('region_id')==bay['id']]
        centers=(np.array([[o['x'],o['y']] for o in obstacles])-[bay['x'],bay['y']])@rotation(bay['yaw'])
        assert sorted(abs(centers[:2,0]))==pytest.approx([5.35,5.35])
        assert abs(centers[2,1])==pytest.approx(1.28)


@pytest.mark.parametrize('length,width',[(4.5,2.2),(5.5,1.9),(float('nan'),2.2)])
def test_impossible_or_nonfinite_dimensions_rejected(length,width):
    with pytest.raises(ValueError):resize_config(source(),length,width)


def test_compact_banks_independent_evaluation_and_actual_short_reverse(tmp_path):
    output=tmp_path/'compact';build(source(),output)
    c=load_config(output/'config.yaml');e=ParkingEnv(c);training=set()
    try:
        for index,bay in enumerate(c['layout']['bays']):
            if bay.get('parking_style')!='parallel':continue
            for band,rows in bay['curriculum_starts'].items():
                assert len(rows)==20
                for row in rows:
                    training.add(json.dumps(row['state'],sort_keys=True))
                    e.reset(options=dict(stage=3,bay_index=index,state=row['state']))
                    assert not e._collision() and not e._outside() and not e.success_geometry()
                    assert not e.paint.contact_ids(footprint(e.state,e.c))
            # A real reverse maneuver can complete the new finish stage.
            state=copy.deepcopy(bay['curriculum_starts']['finish'][0]['state']);state['gear']=-1
            e.reset(options=dict(stage=3,bay_index=index,state=state))
            for _ in range(10):
                _,_,done,truncated,info=e.step([0.,0.]);assert info['reason']!='success'
            e.reset(options=dict(stage=3,bay_index=index,state=state))
            for _ in range(4):e.step([0.,-.1])
            for _ in range(15):
                _,_,done,truncated,info=e.step([0.,0.])
                if done or truncated:break
            assert info['reason']=='success' and info['line_crossings']==0
        for profile in c['auto_training']['profiles']:
            for case in json.loads(Path(profile['validation']).read_text())['cases']:
                assert json.dumps(case['options']['state'],sort_keys=True) not in training
                e.reset(seed=case['seed'],options=case['options']|dict(stage=3))
                assert not e._collision() and not e._outside() and not e.success_geometry()
    finally:e.close()
    with pytest.raises(ValueError,match='Preserve'):build(source(),output)
