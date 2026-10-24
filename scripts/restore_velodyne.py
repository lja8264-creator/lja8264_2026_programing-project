#!/usr/bin/env python3
"""Restore workspace-local official debs using the recorded SHA256 values."""
import hashlib,json,subprocess,tempfile,urllib.request
from pathlib import Path
root=Path(__file__).resolve().parents[1];vendor=root/'vendor/velodyne';target=vendor/'root'
lock=json.loads((vendor/'packages.lock.json').read_text());target.mkdir(parents=True,exist_ok=True)
with tempfile.TemporaryDirectory(prefix='velodyne-debs-') as tmp:
    for row in lock:
        uri=row['uri'];download=uri.replace('http://','https://',1)
        package=Path(tmp)/uri.rsplit('/',1)[-1]
        with urllib.request.urlopen(download,timeout=60) as response:package.write_bytes(response.read())
        if hashlib.sha256(package.read_bytes()).hexdigest()!=row['sha256']:raise SystemExit('SHA256 mismatch: '+row['name'])
        subprocess.run(['dpkg-deb','-x',str(package),str(target)],check=True)
        print('Verified and extracted:',row['name'],row['version'])
print('Restored:',target)
