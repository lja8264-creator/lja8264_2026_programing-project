import numpy as np
from morai_lidar_perception.obstacle_tracking import update_display_kind


def test_threshold_oscillation_does_not_toggle_same_track_render_kind():
    track=dict(structure=False,pillar=False);update_display_kind(track,0.)
    for i in range(1,100):
        track['structure']=bool(i%2);update_display_kind(track,i*.1)
        assert track['display_kind']=='box'
    # Sustained new evidence can correct a genuine initial render choice.
    for i in range(100,111):
        track['structure']=True;update_display_kind(track,i*.1)
    assert track['display_kind']=='structure'
    for i in range(111,120):
        track['structure']=bool(i%2);update_display_kind(track,i*.1)
        assert track['display_kind']=='structure'


def test_opacity_does_not_jump_when_missing_and_reacquired():
    from morai_lidar_perception.map_obstacle_view import MapObstacleView
    from builtin_interfaces.msg import Time
    class Capture:
        def publish(self,m):self.msg=m
    view=MapObstacleView.__new__(MapObstacleView);view.frame='mgeo_local';view.labels=False;view.previous_keys=set();view.retired={};view.boxes_pub=Capture()
    track=dict(id=1,center=np.array([10.,0.,1.]),size=np.array([4.,2.,1.5]),yaw=0.,structure=False,pillar=False,render_cache={})
    alphas=[]
    for coasting,age in [(False,0.),(True,.65),(True,.7),(False,0.)]:
        track.update(coasting=coasting,observation_age=age);view.publish_tracks([track],Time());alphas.append(view.boxes_pub.msg.markers[0].color.a)
    assert max(abs(a-b) for a,b in zip(alphas,alphas[1:]))<=.10001
    assert track['observation_age']==0.  # Rendering does not extend observation life.


def test_uncertain_or_stationary_motion_does_not_shorten_box_presence():
    from morai_lidar_perception.target_motion import display_age_limit
    stationary=dict(motion_verified=False,prediction_error=2.,turn_confidence=.9)
    assert display_age_limit(stationary,.8)==.8
    moving=dict(motion_verified=True,prediction_error=2.,turn_confidence=.9)
    assert display_age_limit(moving,.8)<.8
