from types import SimpleNamespace as NS

import numpy as np
from morai_merge.sim_curve_replay import ACTORS, ENTRY, SimCurveReplay, other_obstacles, packet_contacts


def actor(source, xy):
    return dict(id=0x40000000+source, source_id=source, center=np.r_[xy, 0.],
                size=np.array([5., 2., 1.6]), yaw=0., velocity=np.zeros(2))


def fixture():
    replay = object.__new__(SimCurveReplay)
    replay.reset()
    published = []
    replay.node = NS(route=NS(map_id=1, header='r'), get_logger=lambda: NS(info=lambda _: None),
                     _pack=lambda p, v: NS(path=p, speed=v), _blocked=lambda reason, _: reason)
    replay.poll = lambda: True
    replay.emit = published.append
    scene = [actor(i, xy) for i, xy in ACTORS.items()]
    path = dict(xy=np.asarray(ENTRY)+np.c_[np.arange(20)*.25, np.zeros(20)], yaw=np.zeros(20))
    lane = NS(project=lambda xy: NS(station=xy[0]-ENTRY[0], distance=0., heading=0.))
    driver = NS(passer_follow=None, commit_passer=lambda: None, line=lane, target=lane, extent=lambda: (0., 1.), base=NS(cfg=NS(rear=.2)), phase='WAIT_FOR_GAP', path_reason='FULL_BODY_COLLISION', blocker=scene[0],
                preview=path, motion=NS(validate=lambda p, ego, obs: (not obs, 'test')),
                rear_yield=NS(audit=dict(admission_clear=False)), maneuver_speed=20/3.6, passing_speed=20/3.6)
    return replay, driver, scene, np.r_[ENTRY, 0., 0.], published


def native(status):
    return NS(route_header='r', map_id=1, valid=True, blocked=False, status=status,
              poses=[1, 2, 3], target_speed_mps=4.)


def test_rear_pass_frozen_geometry_then_approved_return():
    replay, d, scene, ego, published = fixture()
    replay.update(d, ego, scene, True)
    assert replay.path is None
    d.rear_yield.audit['admission_clear'] = True
    replay.update(d, ego, scene, True)
    first = replay.path
    assert replay.override.status == 'MORAI_SIM_ACCIDENT_REPLAY'
    assert published[-1] is replay.override
    d.rear_yield.audit['admission_clear'] = False
    replay.update(d, ego, scene, True)
    replay.on_final(native('FOLLOW_GLOBAL'))
    assert 'WAIT_REAR_PASSAGE' in published[-1]
    ego[0] += 1.
    d.preview = None
    d.passing_speed = 2.15
    replay.update(d, ego, scene, True)
    assert replay.path is first and published[-1].speed == 2.15
    replay.on_final(native('FOLLOW_GLOBAL'))
    assert published[-1] is replay.override
    back = native('RETURN_GLOBAL_SMOOTH')
    replay.on_final(back)
    assert published[-1] is replay.override
    ego[0] += 1.
    replay.update(d, ego, scene, True)
    replay.on_final(back)
    assert replay.used and replay.path is None and published[-1] is back


def test_unrelated_objects_and_changed_layout_are_checked():
    replay, d, scene, ego, _ = fixture()
    d.rear_yield.audit['admission_clear'] = True
    scene[1]['center'][0] += 2.
    replay.update(d, ego, scene, True)
    assert replay.path is None
    scene[1]['center'][0] -= 2.
    extra = actor(8, ENTRY)
    replay.update(d, ego, scene+[extra], True)
    assert replay.path is None
    lidar = dict(extra, id=15, center=scene[0]['center'], merge_direction_verified=False)
    assert other_obstacles([*scene, lidar])[0] is lidar
    lidar.update(merge_direction_verified=True, velocity=np.array([2., 0.]))
    assert other_obstacles([*scene, lidar])[0] is lidar


def test_stale_contact_missing_scene_other_contact_and_route_reset():
    replay, d, scene, ego, published = fixture()
    d.rear_yield.audit['admission_clear'] = True
    replay.update(d, ego, scene, True)
    replay.poll = lambda: False
    replay.update(d, ego, scene, True)
    assert replay.override is None
    replay.poll = lambda: True
    replay.update(d, ego, scene, False)
    assert replay.override is None
    replay.contacts = {(1, 3)}
    replay.update(d, ego, scene, True)
    assert replay.override is not None
    replay.contacts.add((1, 8))
    replay.update(d, ego, scene, True)
    replay.on_final(native('FOLLOW_GLOBAL'))
    assert replay.used and 'additional simulator contact' in published[-1]
    replay.reset()
    ordinary = native('FOLLOW_GLOBAL')
    replay.on_final(ordinary)
    assert published[-1] is ordinary


def test_contact_datagram_and_endpoint_hold():
    packet = bytearray(181)
    packet[:15] = b'#CollisionData$'
    packet[39:43] = bytes([1, 0, 3, 0])
    packet[-2:] = b'\r\n'
    assert packet_contacts(packet) == {(1, 3)}
    assert packet_contacts(packet[:-1]) is None
    replay, d, scene, ego, published = fixture()
    d.rear_yield.audit['admission_clear'] = True
    replay.update(d, ego, scene, True)
    ego[:2] = d.preview['xy'][-1]
    replay.update(d, ego, scene, True)
    replay.on_final(native('FOLLOW_GLOBAL'))
    assert 'reached curve endpoint' in published[-1]
    back = native('RETURN_GLOBAL_SMOOTH')
    replay.on_final(back)
    assert published[-1] is back
