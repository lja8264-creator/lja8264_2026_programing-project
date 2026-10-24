"""Directed MGeo graph routing. Explicit lane-change links are excluded."""
import json,heapq,math
import numpy as np

def wrap(a):return (a+math.pi)%(2*math.pi)-math.pi

class Planner:
 def __init__(self,path):
  node_path=path.with_name('node_set.json')
  self.nodes={}
  for node in json.loads(node_path.read_text()):
   point=np.asarray(node['point'],float)
   if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError(f"Invalid node: {node['idx']}")
   if node['idx'] in self.nodes:raise ValueError(f"Duplicate node: {node['idx']}")
   self.nodes[node['idx']]=node
  self.last_nodes=[]
  self.links={};self.out={key:[] for key in self.nodes}
  for l in json.loads(path.read_text()):
   if l.get('lazy_init') or len(l['points'])<2:continue
   for endpoint in ('from_node_idx','to_node_idx'):
    if l[endpoint] not in self.nodes:raise ValueError(f"Link {l['idx']} references missing node {l[endpoint]}")
   xy=np.array(l['points'],float)[:,:2];xy=xy[np.r_[True,np.linalg.norm(np.diff(xy,axis=0),axis=1)>.001]]
   if len(xy)<2:continue
   l=dict(l,xy=xy,arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))])
   self.links[l['idx']]=l;self.out.setdefault(l['from_node_idx'],[]).append(l['idx'])
 def match(self,xy,yaw):
  best=None;nearest=None
  for key,l in self.links.items():
   a=l['xy'][:-1];v=np.diff(l['xy'],axis=0);t=np.clip(np.sum((xy-a)*v,axis=1)/np.sum(v*v,axis=1),0,1)
   q=a+t[:,None]*v;d=np.linalg.norm(q-xy,axis=1);ang=np.abs(wrap(np.arctan2(v[:,1],v[:,0])-yaw))
   j=int(np.argmin(d))
   if nearest is None or d[j]<nearest[0]:nearest=(float(d[j]),float(np.degrees(ang[j])))
   d[ang>math.pi/3]=np.inf
   i=int(np.argmin(d));candidate=(float(d[i]),key,i,float(t[i]),q[i])
   if best is None or candidate[0]<best[0]:best=candidate
  if best is None or best[0]>3:raise ValueError(f'No aligned lane within 3m/60deg; nearest lane: {nearest[0]:.2f}m, heading error {nearest[1]:.1f}deg' if nearest else 'Map has no usable lanes')
  return best
 def route(self,start,goal):
  self.last_nodes=[]
  try:s=self.match(np.array(start[:2]),start[2])
  except ValueError as e:raise ValueError('START: '+str(e)) from e
  try:g=self.match(np.array(goal[:2]),goal[2])
  except ValueError as e:raise ValueError('GOAL: '+str(e)) from e
  sl=self.links[s[1]];gl=self.links[g[1]]
  ss=sl['arc'][s[2]]+s[3]*(sl['arc'][s[2]+1]-sl['arc'][s[2]])
  gs=gl['arc'][g[2]]+g[3]*(gl['arc'][g[2]+1]-gl['arc'][g[2]])
  if s[1]==g[1] and gs>ss:
   points=np.vstack([s[4],sl['xy'][s[2]+1:g[2]+1],g[4]]);ids=[s[1]]
  else:
   origin=sl['to_node_idx'];target=gl['from_node_idx'];dist={origin:0.};prev={};queue=[(0.,origin)]
   while queue:
    cost,node=heapq.heappop(queue)
    if cost!=dist[node]:continue
    if node==target:break
    for key in self.out.get(node,[]):
     l=self.links[key];n=l['to_node_idx'];new=cost+l['arc'][-1]
     if new<dist.get(n,float('inf')):dist[n]=new;prev[n]=(node,key);heapq.heappush(queue,(new,n))
   if target not in dist:raise ValueError('No directed route; lane changes are not supported in this version.')
   mids=[];node=target
   while node!=origin:node,key=prev[node];mids.append(key)
   mids.reverse();ids=[s[1],*mids,g[1]]
   points=np.vstack([s[4],sl['xy'][s[2]+1:],*[self.links[k]['xy'] for k in mids],gl['xy'][:g[2]+1],g[4]])
  points=points[np.r_[True,np.linalg.norm(np.diff(points,axis=0),axis=1)>.02]]
  if len(points)<2:raise ValueError('Goal too close')
  d=np.linalg.norm(np.diff(points,axis=0),axis=1)
  if d.max()>3:raise ValueError('Map has a discontinuous connection >3m')
  arc=np.r_[0,np.cumsum(d)]
  if arc[-1]<2:raise ValueError('Goal must be at least 2m ahead')
  samples=np.linspace(0,arc[-1],max(5,int(arc[-1]/.4)+1))
  result=np.column_stack([np.interp(samples,arc,points[:,i]) for i in (0,1)])
  # Interior nodes actually traversed; endpoints remain projections on links.
  self.last_nodes=[self.links[key]['to_node_idx'] for key in ids[:-1]]
  return result,ids
