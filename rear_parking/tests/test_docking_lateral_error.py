from types import SimpleNamespace
import numpy as np
from parking_rl.model import State
from parking_rl.parallel_refinement import terminal_command


def environment(x,y):
    c=dict(front=3.58,rear=.89,width=1.82,max_speed=1.4)
    state=State(x=x,y=y,gear=-1)
    return SimpleNamespace(c=c,state=state,goal=np.array([0.,0.,0.]),
        estimate=SimpleNamespace(vehicle=state,goal=np.array([0.,0.,0.])),
        sim=dict(success_position=.25,success_angle=.0872665,containment_margin=.04),
        bay=dict(x=1.345,y=0.,yaw=0.,width=3.,depth=6.,boundary_line_width=.09))


def test_longitudinal_ten_centimeters_is_not_enough_with_lateral_offset():
    env=environment(.09,.24)
    assert np.hypot(env.state.x,env.state.y)>.25
    assert terminal_command(env)[1]<0


def test_a_reached_pose_stops_and_unreachable_lateral_error_requires_replanning():
    np.testing.assert_array_equal(terminal_command(environment(.05,.24)),[0.,0.])
    assert terminal_command(environment(.05,.26)) is None
