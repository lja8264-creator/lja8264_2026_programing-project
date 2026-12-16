import math
import numpy as np
from morai_merge.simulator_objects import ObjectFrame,verified_motion


def record(t):
    a=1.+t
    return dict(id=1,kind=1,position=(5*math.sin(a),-5*math.cos(a),0.),
        velocity=(5.,0.,0.),heading_deg=math.degrees(a))


def test_current_course_on_smooth_turn_instead_of_average_course():
    frames=[ObjectFrame(round((100+t)*1e9),round((100+t)*1e9),(record(t),))
            for t in np.linspace(-.3,0.,7)]
    velocity,valid,sigma,reason,observed=verified_motion(record(0),frames[-1],frames[:-1])
    expected=np.array([math.cos(1.),math.sin(1.)])
    assert valid and reason=='BODY_ROTATED_VERIFIED'
    error=math.acos(np.clip(observed@expected/np.linalg.norm(observed),-1,1))
    assert error<math.radians(1.)
    assert np.linalg.norm(observed)==__import__('pytest').approx(5.,rel=.03)


def test_new_actor_still_requires_history():
    r=record(0);f=ObjectFrame(100000000000,100000000000,(r,))
    assert not verified_motion(r,f,[])[1]
