import math
import numpy as np
from morai_lidar_perception.heading_confidence import HeadingConfidence,difference,complete_footprint


def observed(yaw=0.,partial=False):
    p=np.array([[a,b,z] for a in ((2.,) if partial else (-2.,2.)) for b in (-1.,1.) for z in (.2,1.7)])
    c,s=math.cos(yaw),math.sin(yaw);p[:,:2]=p[:,:2]@np.array([[c,s],[-s,c]])
    return dict(size=np.array([4.,2.,1.5]),yaw=yaw,support_points=p)


def test_single_face_is_not_trusted_even_when_fit_claims_full_dimensions():
    assert complete_footprint(observed())
    assert not complete_footprint(observed(partial=True))
    h=HeadingConfidence()
    for i in range(25):h.update(observed(.4,True),i*.1,0.,.2,.4)
    assert h.stopped and h.trusted is None and h.mode=='uncertain'


def test_stop_holds_verified_history_not_last_bad_frame():
    h=HeadingConfidence()
    for i in range(15):h.update(observed(),i*.1,2.,.2,0.,course=0.)
    assert h.trusted is not None
    for i in range(15,40):
        result=h.update(observed(.5,True),i*.1,0.,.2,.5)
    assert h.stopped and abs(result)<1e-8
    assert h.mode=='stationary_held'


def test_wrong_trusted_axis_is_corrected_only_after_sustained_complete_evidence():
    h=HeadingConfidence()
    for i in range(20):h.update(observed(.4),i*.1,0.,.2,.4)
    assert abs(h.trusted-.4)<.01
    for i in range(20,25):result=h.update(observed(),i*.1,0.,.2,0.)
    assert result>.39  # A handful of frames cannot replace the prior.
    for i in range(25,90):result=h.update(observed(),i*.1,0.,.2,0.)
    assert abs(result)<.01 and h.confidence>.5


def test_hysteresis_does_not_chatter_and_requires_sustained_restart():
    h=HeadingConfidence()
    for i in range(10):h.update(observed(),i*.1,0.,.2,0.)
    assert h.stopped
    for i in range(10,30):h.update(observed(),i*.1,.8 if i%2 else 1.,.2,0.)
    assert h.stopped
    for i in range(30,36):h.update(observed(),i*.1,1.2,.2,0.)
    assert not h.stopped


def test_motion_disagreement_and_no_support_cannot_establish_confidence():
    h=HeadingConfidence()
    for i in range(20):h.update(observed(.5),i*.1,2.,.2,.5,course=0.)
    assert h.trusted is None
    h=HeadingConfidence();m=observed();m['support_points']=None
    for i in range(20):h.update(m,i*.1,0.,.2,0.)
    assert h.trusted is None


def test_uncertain_heading_keeps_a_box_instead_of_inflated_cylinder():
    from morai_lidar_perception.map_obstacle_view import MapObstacleView
    from visualization_msgs.msg import Marker
    from builtin_interfaces.msg import Time
    class Capture:
        def publish(self,msg):self.msg=msg
    view=MapObstacleView.__new__(MapObstacleView)
    view.frame='mgeo_local';view.labels=True;view.previous_keys=set();view.retired={};view.boxes_pub=Capture()
    track=dict(id=1,center=np.array([10.,0.,1.]),size=np.array([4.,2.,1.5]),yaw=.4,
               heading_uncertain=True,structure=False,pillar=False)
    view.publish_tracks([track],Time())
    shapes=[m for m in view.boxes_pub.msg.markers if m.type==Marker.CUBE]
    assert len(shapes)==1 and abs(shapes[0].scale.x-4.)<1e-6 and abs(shapes[0].scale.y-2.)<1e-6
    assert abs(shapes[0].pose.orientation.z-math.sin(.2))<1e-6 and shapes[0].color.r==shapes[0].color.g
    assert any('direction ?' in m.text for m in view.boxes_pub.msg.markers)
    track['heading_uncertain']=False
    view.publish_tracks([track],Time())
    assert any(m.type==Marker.CUBE for m in view.boxes_pub.msg.markers)


def test_two_partial_frames_do_not_discard_eight_good_observations():
    h=HeadingConfidence()
    for i in range(10):h.update(observed(partial=i in (3,7)),i*.1,0.,.2,0.)
    assert h.trusted is not None and abs(h.trusted)<.01
