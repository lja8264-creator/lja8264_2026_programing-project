#!/usr/bin/env python3
"""Download signed-APT-index-selected packages into an isolated user prefix."""
import apt, concurrent.futures, hashlib, json, subprocess, urllib.request
from pathlib import Path
root=Path(__file__).resolve().parents[1] / 'autoware_runtime';cache=root/'debs';prefix=root/'root'
cache.mkdir(exist_ok=True);prefix.mkdir(exist_ok=True)
c=apt.Cache()
names=['ros-jazzy-velodyne-driver','ros-jazzy-velodyne-pointcloud']
for name in names:c[name].mark_install(auto_fix=True,auto_inst=True,from_user=True)
packages=[]
for p in c.get_changes():
 if p.marked_delete:raise RuntimeError('Unexpected package removal')
 v=p.candidate
 packages.append(dict(name=p.name,version=v.version,uri=v.uri,sha256=v.sha256))
(root/'lidar-packages.lock.json').write_text(json.dumps(packages,indent=2))
def get(p):
 path=cache/Path(p['uri']).name
 if not path.exists() or hashlib.sha256(path.read_bytes()).hexdigest()!=p['sha256']:
  uri=p['uri']
  with urllib.request.urlopen(uri,timeout=60) as r:path.write_bytes(r.read())
 if hashlib.sha256(path.read_bytes()).hexdigest()!=p['sha256']:raise RuntimeError('Hash mismatch: '+p['name'])
 return path
with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
 paths=list(pool.map(get,packages))
for path in paths:subprocess.run(['dpkg-deb','-x',str(path),str(prefix)],check=True)
print('Extracted',len(paths),'verified packages to',prefix)
