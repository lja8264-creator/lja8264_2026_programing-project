#!/usr/bin/env python3
"""Install the upstream Autoware.AI 1.14 CPU image without a Docker daemon."""
import hashlib, os, pathlib, shutil, tarfile
import requests
BASE = pathlib.Path(__file__).resolve().parent
ROOT = BASE / 'rootfs'
CACHE = BASE / 'layers'
ROOT.mkdir(exist_ok=True)
CACHE.mkdir(exist_ok=True)
s = requests.Session()
token = s.get('https://auth.docker.io/token', params={'service':'registry.docker.io','scope':'repository:autoware/autoware:pull'}, timeout=60).json()['token']
headers = {'Authorization': 'Bearer '+token, 'Accept':'application/vnd.docker.distribution.manifest.v2+json'}
def manifest(ref):
    r=s.get('https://registry-1.docker.io/v2/autoware/autoware/manifests/'+ref,headers=headers,timeout=60);r.raise_for_status();return r.json()
d=manifest('1.14.0-melodic')
if 'manifests' in d:
    d=manifest(next(m['digest'] for m in d['manifests'] if m['platform']['architecture']=='amd64'))
print('Compressed image: %.2f GB' % (sum(l['size'] for l in d['layers'])/1e9), flush=True)
for i,layer in enumerate(d['layers']):
    digest=layer['digest'].split(':')[1]; archive=CACHE/(digest+'.tar.gz'); done=CACHE/(digest+'.done')
    if done.exists():continue
    print('Layer %d/%d: %.0f MB' % (i+1,len(d['layers']),layer['size']/1e6),flush=True)
    if not archive.exists():
        r=s.get('https://registry-1.docker.io/v2/autoware/autoware/blobs/'+layer['digest'],headers=headers,stream=True,timeout=120);r.raise_for_status()
        temp=archive.with_suffix('.part'); h=hashlib.sha256()
        with temp.open('wb') as f:
            for chunk in r.iter_content(1024*1024):f.write(chunk);h.update(chunk)
        if h.hexdigest()!=digest:raise RuntimeError('Layer checksum mismatch')
        temp.rename(archive)
    with tarfile.open(archive) as t:
        for member in t:
            name=pathlib.PurePosixPath(member.name)
            if name.is_absolute() or '..' in name.parts:raise RuntimeError('Unsafe archive path')
            target=ROOT/member.name
            if name.name.startswith('.wh.'):
                if name.name=='.wh..wh..opq':
                    if target.parent.exists():
                        for p in target.parent.iterdir():
                            if p.is_dir() and not p.is_symlink():shutil.rmtree(p)
                            else:p.unlink()
                else:
                    p=target.with_name(name.name[4:])
                    if p.is_dir() and not p.is_symlink():shutil.rmtree(p)
                    elif p.exists() or p.is_symlink():p.unlink()
                continue
            if member.isdev():continue
            # Convert container-absolute symlinks to root-confined relative links.
            if member.issym() and member.linkname.startswith('/'):
                member.linkname=os.path.relpath(ROOT/member.linkname.lstrip('/'),target.parent)
            if not target.parent.resolve().is_relative_to(ROOT.resolve()):raise RuntimeError('Escaping archive parent')
            t.extract(member,ROOT,filter='fully_trusted')
    done.touch()
# The upstream helper assumes sudo. Allow same-user process control in PRoot.
helper = ROOT / 'home/autoware/Autoware/install/runtime_manager/lib/runtime_manager/proc_manager.py'
source = helper.read_text()
source = source.replace('if os.getuid() != 0:', 'if os.getuid() != 0 and os.environ.get("AUTOWARE_UNPRIVILEGED") != "1":')
source = source.replace('\tdrop_capabilities()', '\tif os.getuid() == 0:\n\t\tdrop_capabilities()')
source = source.replace('os.chmod(SOCK_PATH, 0777)', 'os.chmod(SOCK_PATH, 0600)')
helper.write_text(source)
print('Autoware.AI image installed.',flush=True)
