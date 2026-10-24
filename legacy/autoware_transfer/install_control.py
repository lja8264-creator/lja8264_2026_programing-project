#!/usr/bin/env python3
"""Add official control debs in a separate prefix, SHA256 checked against APT."""
import apt,hashlib,json,subprocess,urllib.request,concurrent.futures
from pathlib import Path
root=Path(__file__).resolve().parent/'control_runtime';root.mkdir(exist_ok=True);cache=root/'debs';cache.mkdir(exist_ok=True);prefix=root/'root';prefix.mkdir(exist_ok=True)
existing={}
for f in (root.parents[1]/'autoware_runtime').glob('*packages.lock.json'):
 for item in json.loads(f.read_text()):existing[item['name']]=item['version']
c=apt.Cache();c['ros-jazzy-autoware-simple-pure-pursuit'].mark_install(auto_fix=True,auto_inst=True,from_user=True)
packages=[]
for p in c.get_changes():
 if p.marked_delete:raise RuntimeError('Unexpected removal')
 v=p.candidate
 if existing.get(p.name)==v.version:continue
 packages.append(dict(name=p.name,version=v.version,uri=v.uri,sha256=v.sha256))
(root/'packages.lock.json').write_text(json.dumps(packages,indent=2))
def get(p):
 out=cache/Path(p['uri']).name
 if not out.exists():
  with urllib.request.urlopen(p['uri'],timeout=60) as response:out.write_bytes(response.read())
 if hashlib.sha256(out.read_bytes()).hexdigest()!=p['sha256']:raise RuntimeError('SHA256 mismatch '+p['name'])
 return out
with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:paths=list(pool.map(get,packages))
for path in paths:subprocess.run(['dpkg-deb','-x',str(path),str(prefix)],check=True)
print('Installed into separate prefix:',len(paths),'packages',prefix)
