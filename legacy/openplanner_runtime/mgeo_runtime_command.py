"""Fixed ROS 2 service calls isolated from the ROS 1 manager environment."""
import json
from pathlib import Path
import subprocess

def command(name):
    if name not in ('start', 'stop', 'status'):
        raise ValueError('Unknown command')
    script = Path(__file__).with_name('mgeo_service.py')
    result = subprocess.run(['bash', '-c', 'source /opt/ros/jazzy/setup.bash; exec /usr/bin/python3 "$1" "$2"', 'mgeo-service', str(script), name], capture_output=True, text=True, timeout=8)
    if result.returncode:
        return {'ok': False, 'error': result.stderr.strip() or result.stdout.strip()}
    return json.loads(result.stdout)
