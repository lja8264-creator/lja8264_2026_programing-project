import json,shutil,subprocess,sys
from pathlib import Path
import pytest

@pytest.mark.parametrize('extra,enabled',[([],True),(['merge_enabled:=false'],False)])
def test_follow_launcher_connects_merge_without_changing_braking_or_start_policy(tmp_path,extra,enabled):
    root=Path(__file__).resolve().parents[3]
    shutil.copyfile(root/'run_lattice_follow.sh',tmp_path/'run_lattice_follow.sh')
    (tmp_path/'tools').mkdir();(tmp_path/'tools/morai_sensor_cpu.py').write_text('pass\n')
    target=tmp_path/'run_map_obstacles.sh'
    target.write_text('#!'+sys.executable+'\nimport sys,json\nprint(json.dumps(sys.argv[1:]))\n');target.chmod(0o755)
    r=subprocess.run(['bash',str(tmp_path/'run_lattice_follow.sh'),*extra],capture_output=True,text=True,check=True)
    args=dict(s.split(':=',1)for s in json.loads(r.stdout)if ':='in s)
    assert args['merge_enabled']==str(enabled).lower()
    assert args['merge_simulator_objects']=='true'
    assert args['emergency_braking_enabled']=='false' and args['auto_start']=='false'
    assert args['max_speed_kmh']=='60.0'


def test_simulator_feed_can_be_disabled_without_changing_merge_or_controller(tmp_path):
    root=Path(__file__).resolve().parents[3]
    shutil.copyfile(root/'run_lattice_follow.sh',tmp_path/'run_lattice_follow.sh')
    (tmp_path/'tools').mkdir();(tmp_path/'tools/morai_sensor_cpu.py').write_text('pass\n')
    target=tmp_path/'run_map_obstacles.sh'
    target.write_text('#!'+sys.executable+'\nimport sys,json\nprint(json.dumps(sys.argv[1:]))\n');target.chmod(0o755)
    r=subprocess.run(['bash',str(tmp_path/'run_lattice_follow.sh'),'merge_simulator_objects:=false'],capture_output=True,text=True,check=True)
    args=dict(s.split(':=',1)for s in json.loads(r.stdout)if ':='in s)
    assert args['merge_enabled']=='true' and args['merge_simulator_objects']=='false'
    assert args['emergency_braking_enabled']=='false' and args['max_speed_kmh']=='60.0'
