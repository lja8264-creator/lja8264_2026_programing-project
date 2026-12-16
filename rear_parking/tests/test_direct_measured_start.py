import copy
import json
import math
from pathlib import Path
import pytest
from parking_rl.env import load_config
from parking_rl.direct_live import direct_snapshot_start


def test_reverse_and_measured_front_angle_are_not_replaced_by_centered_drive():
    data=json.loads(Path('rear_parking/reports/stall_recovery_current_snapshot.json').read_text())
    config=load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')
    state,notes=direct_snapshot_start(data,config)
    assert state['gear']==-1
    assert state['steer']==pytest.approx(math.radians(36.25))
    assert state['speed']==data['topics']['/vehicle/state']['speed_mps']
    assert notes['offline_reset_gear']==-1
    bad=copy.deepcopy(data)
    bad['topics']['/vehicle/parking_telemetry']['front_steer_angle_deg_raw']=80.
    with pytest.raises(ValueError,match='steering'):direct_snapshot_start(bad,config)
