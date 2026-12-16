import math
import pytest
from parking_rl.direct_live import validate_start_admission


def config():
    return {'direct_ppo':{'start_admission':{'center':[1.,2.,math.pi-.005],
        'position_tolerance_m':.12,'yaw_tolerance_rad':.02}}}


def test_current_pose_gate_handles_angle_wrap_and_rejects_other_locations():
    validate_start_admission(config(),dict(x=1.05,y=2.,yaw=-math.pi+.005))
    with pytest.raises(ValueError,match='OUTSIDE_VALIDATED'):
        validate_start_admission(config(),dict(x=2.,y=2.,yaw=math.pi))
    with pytest.raises(ValueError,match='OUTSIDE_VALIDATED'):
        validate_start_admission(config(),dict(x=1.,y=2.,yaw=0.))


@pytest.mark.parametrize('value',[0.,-.1,.6,float('nan')])
def test_invalid_start_gate_cannot_authorize_vehicle_commands(value):
    c=config();c['direct_ppo']['start_admission']['position_tolerance_m']=value
    with pytest.raises(ValueError,match='INVALID_PPO_START_ADMISSION'):
        validate_start_admission(c,dict(x=1.,y=2.,yaw=math.pi))
