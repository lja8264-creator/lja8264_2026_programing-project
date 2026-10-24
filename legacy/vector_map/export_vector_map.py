#!/usr/bin/env python3
"""Export one directed chain to legacy Autoware Vector Map CSV (not Lanelet2)."""
import argparse,csv,json,tempfile,math
from pathlib import Path
from editor import export

def convert(graph, output):
    # Revalidate current edited graph, never use a potentially stale route CSV.
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'route.csv';export(graph,path)
        with path.open() as f:points=list(csv.DictReader(f))
    output.mkdir(parents=True,exist_ok=False)
    def write(name,header,rows):
        with (output/name).open('w',newline='') as f:
            w=csv.writer(f);w.writerow(header.split(','));w.writerows(rows)
    xy=[(float(p['x']),float(p['y'])) for p in points];n=len(xy)
    write('point.csv','PID,B,L,H,Bx,Ly,Ref,MCODE1,MCODE2,MCODE3',
          [[i+1,0,0,0,y,x,0,0,0,0] for i,(x,y) in enumerate(xy)])
    write('node.csv','NID,PID',[[i+1,i+1] for i in range(n)])
    distances=[math.dist(a,b) for a,b in zip(xy,xy[1:])]
    dt=[];dist=0
    for i,p in enumerate(points):
        dt.append([i+1,dist,i+1,float(p['yaw']),0,9e10,0,0,1.665,1.665])
        if i<len(distances):dist+=distances[i]
    write('dtlane.csv','DID,Dist,PID,Dir,Apara,r,slope,cant,LW,RW',dt)
    rows=[]
    for i,span in enumerate(distances):
        lid=i+1
        rows.append([lid,lid,lid-1 if i else 0,lid+1 if i<len(distances)-1 else 0,
                     lid,lid+1,0,0,0,0,0,0,0,0,span,1,1,0,3,3,1,0,0])
    write('lane.csv','LnID,DID,BLID,FLID,BNID,FNID,JCT,BLID2,BLID3,BLID4,FLID2,FLID3,FLID4,ClossID,Span,LCnt,Lno,LaneType,LimitVel,RefVel,RoadSecID,LaneChgFG,LinkWAID',rows)
    info={'format':'legacy Autoware Vector Map CSV','points':n,'segments':n-1,'length_m':sum(distances),
          'coordinate_mapping':'Ly=MORAI X, Bx=MORAI Y; H=0 (not measured)',
          'assumptions':['flat Z=0','nominal lane width 3.33m, not surveyed boundaries',
                         'nominal speed 3 km/h','single chain, no junction semantics',
                         'curvature radius placeholder; no traffic lights or stoplines'],
          'runtime_verified':False,'source_format':graph['format']}
    (output/'manifest.json').write_text(json.dumps(info,indent=2))
    return info

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--graph',type=Path,default=Path(__file__).with_name('network.json'))
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();print(json.dumps(convert(json.loads(a.graph.read_text()),a.output),indent=2))
