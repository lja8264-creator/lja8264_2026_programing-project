#!/usr/bin/env python3
"""Install the Linux parking sign into MORAI v.R1.260701.H3. Dry run by default."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
from datetime import datetime

VERSION = 'v.R1.260701.H3'
DLL = 'MoraiParkingSignUiRefresh.dll'
ENTRY = dict(assemblyName='MoraiParkingSignUiRefresh', nameSpace='MoraiParkingSignUi',
             className='ParkingSignUiRefresh', methodName='Initialize', loadTypes=0, isUnityClass=False)


def atomic_write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(content)
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def check_target(root):
    root = root.expanduser().resolve()
    data = root / f'Project/Simulator/Simulator_{VERSION}_Linux/Simulator_Data'
    exe = data.parent / 'Simulator.x86_64'
    if not exe.is_file():
        raise ValueError(f'지원 버전 설치를 찾을 수 없습니다: {exe}')
    for proc in Path('/proc').glob('[0-9]*/exe'):
        try:
            if proc.resolve() == exe.resolve():
                raise ValueError('MORAI Simulator를 종료한 뒤 다시 실행하세요. Launcher는 열어도 됩니다.')
        except (OSError, RuntimeError):
            pass
    return data


def install(root, package, apply=False):
    root = root.expanduser().resolve()
    data = check_target(root)
    manifest = json.loads((package / 'checksums.json').read_text())
    expected = {'lin_extra', 'lin_extra.manifest', 'parking_sign.obstacle',
                'parking_sign.obstacle.manifest', DLL}
    if set(manifest) != expected:
        raise ValueError('패키지 파일 목록이 올바르지 않습니다.')
    payload = {}
    for name, digest in manifest.items():
        content = (package / 'payload' / name).read_bytes()
        if hashlib.sha256(content).hexdigest() != digest:
            raise ValueError(f'패키지 손상: {name}')
        target = data / 'Managed' / name if name == DLL else root / f'Bundle/{VERSION}/Extra' / name
        payload[target] = content
    extra = root / f'Bundle/{VERSION}/Extra'
    # The root manifest lists all extra bundles; never replace another collection.
    if extra.exists():
        others = [p for p in extra.iterdir() if p.is_file() and p.name not in expected]
        if others:
            raise ValueError(f'기존 사용자 Extra 파일이 있어 자동 병합할 수 없습니다: {others}')
    assembly_path = data / 'ScriptingAssemblies.json'
    runtime_path = data / 'RuntimeInitializeOnLoads.json'
    assemblies = json.loads(assembly_path.read_text())
    runtime = json.loads(runtime_path.read_text())
    if len(assemblies['names']) != len(assemblies['types']):
        raise ValueError('ScriptingAssemblies.json 배열 길이가 다릅니다.')
    if DLL not in assemblies['names']:
        assemblies['names'].append(DLL)
        assemblies['types'].append(16)
    if ENTRY not in runtime['root']:
        runtime['root'].append(ENTRY)
    payload[assembly_path] = json.dumps(assemblies, ensure_ascii=False).encode()
    payload[runtime_path] = json.dumps(runtime, ensure_ascii=False).encode()
    for path in payload:
        print(path.relative_to(root))
    if not apply:
        print('검사 완료. 실제 설치: 같은 명령에 --install 추가')
        return
    backup = root / 'ParkingSign_Backup' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    backup.mkdir(parents=True)
    records = {}
    for path in payload:
        rel = str(path.relative_to(root))
        records[rel] = path.exists()
        if path.exists():
            dest = backup / rel
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, dest)
    (backup / 'restore.json').write_text(json.dumps(records, indent=2))
    try:
        for path, content in payload.items():
            atomic_write(path, content)
    except BaseException:
        restore(root, backup)
        raise
    print(f'설치 완료. 백업: {backup}')


def restore(root, backup):
    root = root.expanduser().resolve()
    backup = backup.expanduser().resolve()
    records = json.loads((backup / 'restore.json').read_text())
    for rel, existed in records.items():
        target = (root / rel).resolve()
        if not target.is_relative_to(root):
            raise ValueError('올바르지 않은 백업 경로')
        if existed:
            atomic_write(target, (backup / rel).read_bytes())
        else:
            target.unlink(missing_ok=True)
    print('백업 복구 완료')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('launcher_data', type=Path, help='MoraiLauncher_Lin_Data 폴더')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--install', action='store_true')
    group.add_argument('--restore', type=Path, metavar='BACKUP', help='Simulator 종료 후 백업 복구')
    args = parser.parse_args()
    try:
        if args.restore:
            # Reuse the process/version guard without changing any installation files.
            check_target(args.launcher_data.expanduser().resolve())
            restore(args.launcher_data, args.restore)
        else:
            install(args.launcher_data, Path(__file__).resolve().parent, args.install)
    except (ValueError, OSError, KeyError) as error:
        parser.exit(1, f'오류: {error}\n')


if __name__ == '__main__':
    main()
