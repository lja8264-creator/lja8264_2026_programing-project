#!/usr/bin/env python3
"""Recorded route editor. JSON graph is an intermediate format, not OpenPlanner."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]

def read_route(path):
    with open(path) as f:rows=list(csv.DictReader(f))
    points=np.array([[float(r[k]) for k in ('x','y','yaw','map_id')] for r in rows])
    if len(points)<2 or not np.isfinite(points).all():raise ValueError('Invalid route')
    if len(np.unique(points[:,3]))!=1:raise ValueError('Mixed map IDs')
    if np.any(np.linalg.norm(np.diff(points[:,:2],axis=0),axis=1)>3):raise ValueError('Route gap >3m')
    return points

def build(paths):
    lanes=[]
    for i,p in enumerate(paths):
        r=read_route(p)
        lanes.append(dict(id=f'lane_{i+1:02}',source=str(p),map_id=int(r[0,3]),points=r[:,:2].tolist()))
    graph=dict(format='morai_route_graph_v1',frame='MORAI XY metres',lanes=lanes,connections=[])
    for a,b in zip(lanes,lanes[1:]):connect(graph,a['id'],b['id'])
    return graph

def connect(g,source,target):
    lanes={l['id']:l for l in g['lanes']};a,b=lanes[source],lanes[target]
    if source==target:raise ValueError('Cannot connect lane to itself')
    if a['map_id']!=b['map_id']:raise ValueError('Different map IDs')
    gap=np.linalg.norm(np.array(a['points'][-1])-b['points'][0])
    if gap>2:raise ValueError(f'Endpoint gap {gap:.2f}m >2m; move endpoints first')
    edge=[source,target]
    if edge not in g['connections']:g['connections'].append(edge)

def export(g,path):
    # Export only a single directed chain; never silently join disconnected lanes.
    lanes={l['id']:l for l in g['lanes']};following={};incoming=set()
    for a,b in g['connections']:
        if a in following or b in incoming:raise ValueError('CSV export requires a single chain without branches')
        connect_check=dict(lanes=g['lanes'],connections=[]);connect(connect_check,a,b)
        following[a]=b;incoming.add(b)
    starts=set(lanes)-incoming
    if len(starts)!=1:raise ValueError('CSV export requires one connected chain')
    key=starts.pop();seen=set();points=[];map_id=lanes[key]['map_id']
    while key not in seen:
        seen.add(key);lane=lanes[key]
        if lane['map_id']!=map_id:raise ValueError('Mixed maps')
        points.extend(lane['points'])
        if key not in following:break
        key=following[key]
    if len(seen)!=len(lanes) or key in following:raise ValueError('Disconnected or cyclic graph')
    xy=np.array(points,dtype=float)
    if not np.isfinite(xy).all():raise ValueError('Invalid coordinates')
    xy=xy[np.r_[True,np.linalg.norm(np.diff(xy,axis=0),axis=1)>.02]]
    if len(xy)<5:raise ValueError('Too few points')
    d=np.diff(xy,axis=0)
    if np.any(np.linalg.norm(d,axis=1)>3):raise ValueError('Edited route has gap >3m')
    yaw=np.arctan2(d[:,1],d[:,0]);yaw=np.r_[yaw,yaw[-1]]
    temp=path.with_suffix('.tmp')
    with temp.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['x','y','yaw','map_id'])
        w.writerows([*p,float(y),map_id] for p,y in zip(xy,yaw))
    temp.replace(path)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--graph',type=Path,default=ROOT/'vector_map/network.json')
    p.add_argument('--init',type=Path,nargs='+')
    p.add_argument('--no-gui',action='store_true')
    a=p.parse_args()
    if a.init:
        if a.graph.exists():p.error('Graph already exists; use another --graph path')
        g=build(a.init);a.graph.write_text(json.dumps(g,indent=2))
    else:g=json.loads(a.graph.read_text())
    out=a.graph.with_name(a.graph.stem+'_route.csv')
    if a.no_gui:export(g,out);print(out);return
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(10,8));state={'lane':0,'point':None,'pending':None,'undo':[],'message':''}
    def backup():state['undo'].append(json.dumps(g))
    def redraw():
        limits=(ax.get_xlim(),ax.get_ylim()) if ax.has_data() else None
        ax.clear()
        for i,l in enumerate(g['lanes']):
            xy=np.array(l['points']);ax.plot(xy[:,0],xy[:,1],'.-',label=l['id'],alpha=1 if i==state['lane'] else .4)
            ax.annotate(l['id']+' START',xy[0]);ax.plot(*xy[-1],'s')
            if len(xy)>1:ax.annotate('',xy[-1],xy[-2],arrowprops=dict(arrowstyle='->'))
        lanes={l['id']:l for l in g['lanes']}
        for source,target in g['connections']:
            x,y=np.array([lanes[source]['points'][-1],lanes[target]['points'][0]]).T
            ax.plot(x,y,'k--')
        if state['point'] is not None:
            xy=g['lanes'][state['lane']]['points'][state['point']];ax.plot(*xy,'ro',markersize=10,fillstyle='none')
        ax.set_aspect('equal',adjustable='datalim');ax.grid();ax.legend();ax.set(xlabel='MORAI X (m)',ylabel='MORAI Y (m)')
        ax.set_title('Click: select | Right click: move | Tab: lane | U: undo\nC: connection start/end (Tab selects target) | X: remove outgoing | S: save + export\n'+state['message'])
        if limits:ax.set_xlim(limits[0]);ax.set_ylim(limits[1])
        fig.canvas.draw_idle()
    def click(e):
        if e.inaxes!=ax or fig.canvas.toolbar.mode:return
        lane=g['lanes'][state['lane']]
        if e.button==1:
            display=ax.transData.transform(np.array(lane['points']));state['point']=int(np.argmin(np.linalg.norm(display-[e.x,e.y],axis=1)))
        elif e.button==3 and state['point'] is not None:
            backup();lane['points'][state['point']]=[e.xdata,e.ydata]
        redraw()
    def key(e):
        nonlocal g
        try:
            if e.key=='tab':state['lane']=(state['lane']+1)%len(g['lanes']);state['point']=None
            elif e.key=='u' and state['undo']:g=json.loads(state['undo'].pop());state['point']=None
            elif e.key=='c':
                target=g['lanes'][state['lane']]['id']
                if state['pending'] is None:state['pending']=target;state['message']='Source '+target+'; Tab to target then C'
                else:
                    backup();connect(g,state['pending'],target);state['pending']=None;state['message']='Connected'
            elif e.key=='x':
                backup();source=g['lanes'][state['lane']]['id'];g['connections']=[edge for edge in g['connections'] if edge[0]!=source]
            elif e.key=='s':
                # Preserve editable graph even when CSV is not a single valid chain.
                tmp=a.graph.with_suffix('.tmp');tmp.write_text(json.dumps(g,indent=2));tmp.replace(a.graph)
                export(g,out);state['message']='Saved '+out.name
            redraw()
        except ValueError as exc:state['message']=str(exc);redraw()
    # Free S from matplotlib's default save-image action.
    plt.rcParams['keymap.save']=[]
    fig.canvas.mpl_connect('button_press_event',click);fig.canvas.mpl_connect('key_press_event',key)
    redraw();plt.show()

if __name__=='__main__':main()
