#!/usr/bin/env python3
"""Copy recorded binary XYZI PCDs into MGeo local coordinates; never edit sources."""
import hashlib,json
from pathlib import Path
import numpy as np
from export import ROOT,digest

def convert(source,out,manifest):
 metadata=json.loads((source/'metadata.json').read_text());origin=metadata.get('origin_xyz')
 if origin is None:raise ValueError('PCD recording origin unavailable')
 delta=np.array(origin)+np.array(manifest['sim_origin'])-np.array(manifest['mgeo_origin'])
 with (source/'map.pcd').open('rb') as f:
  header=[]
  while True:
   line=f.readline()
   if not line:raise ValueError('Missing PCD DATA header')
   header.append(line)
   if line.startswith(b'DATA '):break
  values={s.split()[0].decode():s.split()[1:] for s in header if s.strip() and not s.startswith(b'#')}
  if values['DATA']!=[b'binary'] or values['FIELDS']!=[b'x',b'y',b'z',b'intensity'] or values['SIZE']!=[b'4']*4 or values['TYPE']!=[b'F']*4 or values['COUNT']!=[b'1']*4:raise ValueError('Unsupported PCD layout')
  pts=np.frombuffer(f.read(),dtype='<f4').copy().reshape(-1,4)
  if len(pts)!=int(values['POINTS'][0]):raise ValueError('PCD point count mismatch')
  pts[:,:3]+=delta
 out.mkdir(exist_ok=False)
 with (out/'pointcloud_map.pcd').open('xb') as f:f.write(b''.join(header));f.write(pts.astype('<f4').tobytes())
 report={'source':str(source.resolve()),'source_sha256':digest(source/'map.pcd'),'metadata_sha256':digest(source/'metadata.json'),'offset_xyz':delta.tolist(),'points':len(pts),'frame':'map','map_match_verified':False,'use_for_localization':False,'recording_method':metadata.get('method'),'fault':metadata.get('fault')}
 (out/'conversion.json').write_text(json.dumps(report,indent=2));return report
if __name__=='__main__':
 output=ROOT/'autoware_transfer/katri_v2/pointcloud_candidates';output.mkdir(exist_ok=False);manifest=json.loads((output.parent/'manifest.json').read_text());reports=[]
 for path in sorted((ROOT/'maps').glob('*/map.pcd')):
  if not (path.parent/'metadata.json').exists():continue
  try:reports.append(convert(path.parent,output/path.parent.name,manifest))
  except ValueError as e:reports.append({'source':str(path),'skipped':str(e)})
 (output/'index.json').write_text(json.dumps(reports,indent=2));print(json.dumps([{'source':r['source'],'points':r.get('points'),'skipped':r.get('skipped')} for r in reports],indent=2))
