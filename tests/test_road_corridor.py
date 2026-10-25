import json
from pathlib import Path
import numpy as np
from morai_navigation.lattice_road import LatticeRoad


def rows(separation=3.54,permitted=True,opposite=False):
    a={'idx':'a','points':[[float(x),0.,0.] for x in range(31)],
       'width_start':3.5,'width_end':3.5,'can_move_left_lane':permitted,
       'left_lane_change_dst_link_idx':'b'}
    b={'idx':'b','points':[[float(x),separation,0.] for x in range(31)],'width_start':3.5,'width_end':3.5}
    if opposite:b['points'].reverse()
    return [a,b]


def at(road,x,y,yaw=0.):return road.contains(np.array([[[x,y]]]),np.array([yaw]))


def test_permitted_adjacent_lane_interiors_do_not_have_centimetre_cracks():
    road=LatticeRoad(rows(),['a','b'])
    assert at(road,15.,1.77)
    assert not at(road,15.,5.4)  # No expansion of the outer road edge.
    assert not at(road,-2.,1.77)  # No extension beyond the paired lane ends.


def test_bridges_exclude_nonpermitted_opposite_and_separated_roads():
    assert not at(LatticeRoad(rows(permitted=False),['a','b']),15.,1.77)
    assert not at(LatticeRoad(rows(opposite=True),['a','b']),15.,1.77)
    assert not at(LatticeRoad(rows(separation=5.),['a','b']),15.,2.5)
    assert not at(LatticeRoad(rows(),['a']),15.,1.77,np.pi)


def test_recorded_katri_lane_change_gap_is_inside_permitted_road():
    path=Path(__file__).resolve().parents[1]/'src/morai_navigation/maps/katri/link_set.json'
    road=LatticeRoad(json.loads(path.read_text()),['A219BS010403','A219BS010404'])
    # Real stopped scene: nearest lane tube was 1.7705m from the front corner
    # while each nominal lane half-width was 1.75m.
    assert at(road,132.5457824915153,1331.7773482841349,np.deg2rad(67.68166238198432))
