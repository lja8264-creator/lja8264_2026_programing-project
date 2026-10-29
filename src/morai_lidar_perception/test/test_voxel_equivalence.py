"""Lexicographic voxel grouping must preserve every bit of detector output."""
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest
import yaml

import morai_lidar_perception.detection_core as core


def original_voxelize(points,size):
    if not len(points):return points.copy()
    keys=np.floor(points/size).astype(np.int64)
    _,inverse,counts=np.unique(keys,axis=0,return_inverse=True,return_counts=True)
    sums=np.zeros((len(counts),3),float)
    np.add.at(sums,inverse,points)
    return sums/counts[:,None]


@pytest.mark.parametrize('size',[.05,.15,.5,2.])
@pytest.mark.parametrize('count',[0,1,2,57,4096])
def test_random_negative_coordinates_and_duplicates_are_bit_identical(size,count):
    rng=np.random.default_rng(6713+count)
    points=rng.uniform(-100.,100.,size=(count,3))
    if count>2:
        points[::3]=points[0]
        rng.shuffle(points)
    before=points.copy()
    assert np.array_equal(core.voxelize(points,size),original_voxelize(points,size))
    assert np.array_equal(points,before)


@pytest.mark.parametrize('size',[.125,.15,1.])
def test_voxel_faces_and_adjacent_representable_values_preserve_order(size):
    faces=np.arange(-5.,6.)*size
    values=np.r_[np.nextafter(faces,-np.inf),faces,np.nextafter(faces,np.inf)]
    points=np.array(np.meshgrid(values,values[:9],values[-9:],indexing='ij')).reshape(3,-1).T
    points=np.vstack((points,points[::-1],points[::7]))
    assert np.array_equal(core.voxelize(points,size),original_voxelize(points,size))


def test_safe_int64_extremes_do_not_depend_on_packed_coordinate_arithmetic():
    size=.125
    keys=np.array([[-2**62,2**62,0],[2**62,-2**62,2**61],
        [-2**62,2**62,0],[0,0,-2**62],[2**62,2**62,2**62],
        [-2**62+2048,2**62-2048,0]],dtype=np.int64)
    points=keys.astype(float)*size
    assert np.array_equal(core.voxelize(points,size),original_voxelize(points,size))


def test_same_voxel_keeps_original_nonassociative_accumulation_order():
    # These positive points share a huge voxel, but summation order changes
    # the low bits. Sorting point rows before accumulation would break parity.
    points=np.array([[1e16,1.,2.],[1.,2.,3.],[1.,3.,4.],[1.,4.,5.]])
    assert np.array_equal(core.voxelize(points,1e18),original_voxelize(points,1e18))


def assert_exact_result(actual,expected):
    assert (actual.valid,actual.status,actual.input_count)==(expected.valid,expected.status,expected.input_count)
    for field in ('filtered','ground','obstacle_points','plane'):
        assert np.array_equal(getattr(actual,field),getattr(expected,field)),field
    assert len(actual.objects)==len(expected.objects)
    for a,b in zip(actual.objects,expected.objects):
        assert a.keys()==b.keys()
        for key in a:assert np.array_equal(a[key],b[key]),key


@pytest.mark.parametrize('filename',[
    'cruise30_live_base_deskewed.npy','dense_ground_corrected_cloud.npy','profile_cloud.npy'])
def test_complete_recorded_detector_results_are_bit_identical(monkeypatch,filename):
    root=Path(__file__).resolve().parents[3]
    path=root/'verification'/filename
    if not path.exists():pytest.skip('Saved cloud evidence is not present')
    settings=yaml.safe_load((root/'src/morai_lidar_perception/config/lidar.yaml').read_text())['lidar_obstacle_detector']['ros__parameters']
    cfg=core.Config(**{key:value for key,value in settings.items() if key in asdict(core.Config())})
    points=np.load(path);before=points.copy()
    actual=core.detect(points,cfg)
    monkeypatch.setattr(core,'voxelize',original_voxelize)
    expected=core.detect(points,cfg)
    assert_exact_result(actual,expected)
    assert np.array_equal(points,before)
