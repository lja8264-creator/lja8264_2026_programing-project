#!/usr/bin/env python3
"""Export selected MGeo without modifying any source. New output directory only."""
import argparse, csv, hashlib, json, math, shutil
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
def digest(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
 return h.hexdigest()
def tags(el, values):
 for k,v in values.items(): ET.SubElement(el,'tag',k=k,v=str(v))
def export(source, plan_path, output):
 info=json.loads((source/'global_info.json').read_text())
 all_links=json.loads((source/'link_set.json').read_text())
 plan=json.loads(plan_path.read_text())
 links={l['idx']:l for l in all_links if not l.get('lazy_init') and len(l['points'])>=2}
 for l in links.values():
  xyz=np.asarray(l['points'],float)
  xyz=xyz[np.r_[True,np.linalg.norm(np.diff(xyz,axis=0),axis=1)>1e-6]]
  if len(xyz)<2:raise ValueError(f'Degenerate link {l["idx"]}')
  l['points']=xyz.tolist()
 ids=[]
 for k in plan['links']:
  if not ids or ids[-1]!=k: ids.append(k)
 if not ids or any(k not in links for k in ids):raise ValueError('Route references missing/non-driving MGeo links')
 if plan.get('frame')!='mgeo_local':raise ValueError('Expected mgeo_local route')
 for a,b in zip(ids,ids[1:]):
  if links[a]['to_node_idx']!=links[b]['from_node_idx']:raise ValueError(f'Disconnected route: {a} -> {b}')
 if len(ids)!=len(set(ids)):raise ValueError('Looped routes need separate Lanelet segments; refusing ambiguous import')
 output.mkdir(parents=True,exist_ok=False)
 osm=ET.Element('osm',version='0.6',generator='morai_tools_autoware_transfer')
 ET.SubElement(osm,'MetaInfo',format_version='1',map_version='1')
 counter=0
 def new_id():
  nonlocal counter
  counter+=1;return counter
 def node(xyz):
  ident=new_id();e=ET.SubElement(osm,'node',id=str(ident),lat='0',lon='0',version='1',visible='true')
  tags(e,{'local_x':f'{xyz[0]:.9f}','local_y':f'{xyz[1]:.9f}','ele':f'{xyz[2]:.9f}'})
  return ident
 def way(points,attrs):
  ident=new_id();e=ET.SubElement(osm,'way',id=str(ident),version='1',visible='true')
  for p in points:ET.SubElement(e,'nd',ref=str(p))
  tags(e,attrs);return ident
 # Shared endpoint cross sections make graph successors explicit. The geometry is
 # a planning candidate; junction endpoint normals are averaged, not surveyed.
 ends={}
 for l in links.values():
  p=np.asarray(l['points'],float)
  if p.shape[1]!=3 or not np.isfinite(p).all():raise ValueError('Invalid MGeo geometry')
  for side,i,j in [('from_node_idx',0,1),('to_node_idx',-1,-2)]:
   d=p[i,:2]-p[j,:2] if i==-1 else p[j,:2]-p[i,:2];length=np.linalg.norm(d)
   if length<1e-6:raise ValueError(f'Duplicate endpoint on {l["idx"]}')
   width=float(l.get('width_end' if i==-1 else 'width_start',3.5) or 3.5)
   if not 1<=width<=10:raise ValueError('Invalid MGeo lane width')
   ends.setdefault(l[side],[]).append((p[i],d/length,width))
 endpoint={};warnings=[]
 for k,vals in ends.items():
  coords=np.array([v[0] for v in vals]);base=coords.mean(axis=0)
  if np.max(np.linalg.norm(coords-base,axis=1))>.5:raise ValueError(f'Endpoint mismatch at {k}')
  direction=np.sum([v[1] for v in vals],axis=0)
  if np.linalg.norm(direction)<.1:direction=vals[0][1];warnings.append(f'Ambiguous junction orientation: {k}')
  direction/=np.linalg.norm(direction);normal=np.array([-direction[1],direction[0],0.])
  width=min(v[2] for v in vals)
  endpoint[k]=(node(base+normal*width/2),node(base-normal*width/2),node(base))
 mapping={};relations=[]
 for key,l in links.items():
  p=np.asarray(l['points'],float);d=np.gradient(p[:,:2],axis=0);norm=np.linalg.norm(d,axis=1)
  if np.any(norm<1e-8):raise ValueError(f'Degenerate link {key}')
  normal=np.column_stack([-d[:,1]/norm,d[:,0]/norm,np.zeros(len(p))])
  widths=np.linspace(float(l.get('width_start',3.5) or 3.5),float(l.get('width_end',3.5) or 3.5),len(p))
  start=endpoint[l['from_node_idx']];end=endpoint[l['to_node_idx']]
  bounds=[]
  for sign,index in [(1,0),(-1,1)]:
   q=p+normal*(sign*widths[:,None]/2)
   bounds.append(way([start[index],*[node(x) for x in q[1:-1]],end[index]],{'type':'virtual','subtype':'solid','lane_change':'no'}))
  center=way([start[2],*[node(x) for x in p[1:-1]],end[2]],{})
  ident=new_id();mapping[key]=ident
  relations.append((ident,bounds,center,l))
 for ident,bounds,center,l in relations:
  e=ET.SubElement(osm,'relation',id=str(ident),version='1',visible='true')
  for role,ref in [('left',bounds[0]),('right',bounds[1]),('centerline',center)]:ET.SubElement(e,'member',type='way',ref=str(ref),role=role)
  tags(e,{'type':'lanelet','subtype':'road','location':'urban','one_way':'yes','participant:vehicle':'yes','speed_limit':'3','mgeo_link_id':l['idx'],'morai_transfer:boundary':'estimated_from_centerline'})
 ET.indent(osm);ET.ElementTree(osm).write(output/'lanelet2_map.osm',encoding='utf-8',xml_declaration=True)
 (output/'map_projector_info.yaml').write_text('projector_type: Local\n')
 # Exact original XY, with height interpolated from its closest route link.
 points=np.asarray(plan['points'],float);route_xyz=np.vstack([links[k]['points'] for k in ids])
 xyz=[]
 for xy in points:
  a=route_xyz[:-1];v=np.diff(route_xyz,axis=0);den=np.sum(v[:,:2]**2,axis=1);t=np.clip(np.sum((xy-a[:,:2])*v[:,:2],axis=1)/np.maximum(den,1e-12),0,1)
  q=a+t[:,None]*v;i=int(np.argmin(np.linalg.norm(q[:,:2]-xy,axis=1)));xyz.append([*xy,float(q[i,2])])
 yaw=np.arctan2(np.gradient(points[:,1]),np.gradient(points[:,0]))
 with (output/'recorded_route.csv').open('x',newline='') as f:
  w=csv.writer(f);w.writerow(['x','y','z','yaw','velocity_mps']);w.writerows([*p,float(a),3/3.6] for p,a in zip(xyz,yaw))
 route={'frame':'map','mgeo_links':ids,'lanelet_ids':[mapping[k] for k in ids],'goal':[*xyz[-1],float(yaw[-1])],'start':[*xyz[0],float(yaw[0])],'points':xyz,'yaw':yaw.tolist(),'speed_limit_kmh':3}
 (output/'route.json').write_text(json.dumps(route,indent=2))
 (output/'link_id_map.json').write_text(json.dumps(mapping,indent=2))
 shutil.copy2(plan_path,output/'original_plan.json')
 manifest={'source_mgeo':str(source.resolve()),'source_plan':str(plan_path.resolve()),'source_sha256':{str(p.resolve()):digest(p) for p in [*sorted(source.glob('*.json')),plan_path]},'mgeo_origin':info['local_origin_in_global'],'crs':info['global_coordinate_system'],'sim_origin':json.loads((ROOT/'mgeo_lanes/map_selection.json').read_text())['evidence']['sim_origin'],'lanelets':len(links),'route_lanelets':len(ids),'route_points':len(points),'boundary_mode':'ALL estimated from centerline and MGeo width; original lane marks not yet converted','traffic_rules_converted':False,'full_map_version_match_verified':False,'warnings':warnings,'status':'planning_candidate_not_validated_for_driving'}
 (output/'manifest.json').write_text(json.dumps(manifest,indent=2))
 return manifest
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path);p.add_argument('--plan',type=Path,default=ROOT/'mgeo_lanes/last_plan.json');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 source=a.source or Path(json.loads((ROOT/'mgeo_lanes/map_selection.json').read_text())['selected'])
 print(json.dumps(export(source,a.plan,a.output),indent=2))
