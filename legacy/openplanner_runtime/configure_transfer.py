#!/usr/bin/env python3
"""Add the ROS 2 transfer controls to the upstream Computing tree."""
from pathlib import Path
import yaml

BASE = Path(__file__).resolve().parent
config = BASE / 'rootfs/home/autoware/Autoware/install/runtime_manager/lib/runtime_manager/computing.yaml'
group = {
    'name': 'MORAI ROS 2 Transfer',
    'desc': 'ROS 2 Jazzy map, route, official controller and MORAI bridges. Choose one mode.',
    'subs': [
        {'name': 'MORAI preview (no vehicle commands)',
         'desc': 'Start maps, controller, status bridge and RViz2. Uncheck to stop all.',
         'cmd': 'python /home/autoware/shared_dir/transfer-client.py preview'},
        {'name': 'MORAI drive-enabled (manual engage)',
         'desc': 'Permit control; import_route.sh and drive_start.sh still required. Uncheck to stop and brake.',
         'cmd': 'python /home/autoware/shared_dir/transfer-client.py drive-enabled'},
    ],
}


mgeo_group = {
    'name': 'MGeo RViz Navigation',
    'desc': 'Original MGeo map and link routing. Start session, select RViz goals, then engage.',
    'subs': [
        {'name': 'MGeo map + planner (3 km/h)',
         'desc': 'Open RViz and receive MORAI status. Uncheck to stop and close session.',
         'cmd': 'python /home/autoware/shared_dir/transfer-client.py mgeo'},
        {'name': 'MGeo DRIVE (uncheck to STOP)',
         'desc': 'Requires a valid RViz route and fresh vehicle status. Uncheck to brake.',
         'cmd': 'python /home/autoware/shared_dir/transfer-client.py mgeo-drive'},
    ],
}


bev_group = {
    'name': 'MORAI Bird Eye View',
    'desc': 'Existing camera perspective transform and sliding-window lane display.',
    'subs': [{'name': 'Bird Eye View + Sliding Windows',
              'desc': 'Camera UDP 9092. Uncheck to close; can run alongside MGeo.',
              'cmd': 'python /home/autoware/shared_dir/transfer-client.py bev'}],
}


def add_group(item):
    original = config.read_text()
    data = yaml.safe_load(original)
    groups = data['subs'][0]['subs']
    if any(existing.get('name') == item['name'] for existing in groups):
        return
    # Preserve the upstream comments and formatting by appending one YAML subtree.
    marker = '\n- subs :'
    pos = original.find(marker, original.find(marker) + len(marker))
    if pos < 0:
        raise RuntimeError('Unexpected Computing tree format')
    addition = yaml.safe_dump([item], sort_keys=False, width=120)
    addition = ''.join('  ' + line + '\n' for line in addition.splitlines())
    updated = original[:pos] + '\n' + addition.rstrip('\n') + original[pos:]
    parsed = yaml.safe_load(updated)
    assert parsed['subs'][0]['subs'][-1] == item
    backup = config.with_suffix('.yaml.before-morai-transfer')
    if not backup.exists():
        backup.write_text(original)
    config.write_text(updated)


def main():
    add_group(group)
    add_group(mgeo_group)
    add_group(bev_group)


if __name__ == '__main__':
    main()
