import pytest
from parking_rl.env import ParkingEnv


@pytest.mark.parametrize('gear',[-1,1])
def test_configured_starting_gear_does_not_teleport_speed(config,gear):
    config['simulation']['initial_gear']=gear
    env=ParkingEnv(config);_,info=env.reset(seed=42)
    assert info['state']['gear']==gear and info['state']['speed']==0.
    env.step([0,.5*gear]);assert abs(env.state.speed)<.2
    env.close()


def test_invalid_initial_gear_rejected(config):
    config['simulation']['initial_gear']=0
    with pytest.raises(ValueError):ParkingEnv(config).reset(seed=42)
