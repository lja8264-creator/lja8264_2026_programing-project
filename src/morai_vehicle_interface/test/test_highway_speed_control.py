from types import SimpleNamespace
import pytest
from morai_vehicle_interface.vehicle_command_bridge import highway_speed_control, drive_target


@pytest.mark.parametrize('requested, expected', [(0,0), (27,60), (56,60), (60,60), (93,93), (120,100)])
@pytest.mark.parametrize('emergency', [False, True])
def test_morai_highway(requested, expected, emergency):
    event = dict(emergency=emergency, speed_cap_mps=27/3.6)
    limit = 100/3.6
    result = highway_speed_control(event, True, limit)
    command = SimpleNamespace(stop=False, target_speed_mps=requested/3.6)
    assert not result['emergency']
    assert result['predicted_speed_cap_mps'] == 27/3.6
    assert drive_target(command, result, limit)*3.6 == pytest.approx(expected)
    ordinary = highway_speed_control(event, False, limit)
    assert ordinary is event
    assert drive_target(command, ordinary, limit)*3.6 == pytest.approx(min(requested,27))
    command.stop = True
    assert drive_target(command, result, limit) == 0
    assert drive_target(SimpleNamespace(stop=False,target_speed_mps=20),
                        dict(result,speed_cap_mps=5), limit) == 5
