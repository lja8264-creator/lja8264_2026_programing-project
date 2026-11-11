"""Route-bound original sensor relay, independent of slow geometry searches."""
import base64,json,math
from .simulator_objects import parse_objects,simulator_scene
from .execution_fusion import execution_occupancy
from .execution_context import mark_scope
from .node import MergeAdvisorNode
from morai_common.occupancy import decode_occupancy
from types import SimpleNamespace


def encode_sources(frames,route_key,map_id,frame,transform,bound_since_ns):
    frames=[f for f in frames if f.packet is not None and f.receipt_ns>bound_since_ns][-12:]
    return json.dumps(dict(schema=1,route=list(route_key),map_id=map_id,frame=frame,
        transform=list(transform),bound_since_ns=bound_since_ns,
        frames=[dict(receipt_ns=f.receipt_ns,packet=base64.b64encode(f.packet).decode('ascii'))for f in frames]),
        separators=(',',':'))


def decode_sources(text):
    try:
        if not isinstance(text,str)or len(text)>100_000:raise ValueError()
        d=json.loads(text)
        if type(d['schema'])is not int or d['schema']!=1 or not isinstance(d['route'],list)or len(d['route'])!=2:raise ValueError()
        if not all(type(v)is int for v in d['route'])or not 0<=d['route'][1]<10**9:raise ValueError()
        if type(d['map_id'])is not int or d['map_id']<0 or not isinstance(d['frame'],str):raise ValueError()
        if type(d['bound_since_ns'])is not int or d['bound_since_ns']<=0:raise ValueError()
        if not isinstance(d['transform'],list)or len(d['transform'])!=4 or not all(type(v)in(float,int)and math.isfinite(v)and abs(v)<1e7 for v in d['transform']):raise ValueError()
        if not 2<=len(d['frames'])<=12:raise ValueError()
        frames=[]
        for item in d['frames']:
            receipt=item['receipt_ns']
            if type(receipt)is not int or receipt<=d['bound_since_ns']:raise ValueError()
            f=parse_objects(base64.b64decode(item['packet'],validate=True),receipt)
            if frames and(f.source_ns<=frames[-1].source_ns or f.receipt_ns<frames[-1].receipt_ns):raise ValueError()
            frames.append(f)
        return dict(d,frames=tuple(frames))
    except Exception as error:raise ValueError('INVALID_LIVE_MERGE_SOURCE')from error


def source_matches(source,now,route,frame):
    return bool(source is not None and source['route']==[route.header.stamp.sec,route.header.stamp.nanosec]
        and source['map_id']==route.map_id and source['frame']==frame
        and source['bound_since_ns']>=route.header.stamp.sec*10**9+route.header.stamp.nanosec
        and 0<=now-source['frames'][-1].receipt_ns/1e9<=.3)


def fuse_sources(canonical,source,now,route,frame,scope,*,lidar_max_age=.5):
    if not source_matches(source,now,route,frame):raise ValueError('LIVE_MERGE_TRUTH_STALE_OR_ROUTE_MISMATCH')
    decoded,_=decode_occupancy(canonical,now,frame,route.map_id,lidar_max_age)
    latest=source['frames'][-1]
    previous=[f for f in source['frames'][:-1]if .015<=(latest.source_ns-f.source_ns)/1e9<=.3]
    if not previous:raise ValueError('LIVE_MERGE_MOTION_HISTORY_MISSING')
    truth,tracks=simulator_scene(latest,now,source['transform'],previous)
    lidar=MergeAdvisorNode._gap_objects(SimpleNamespace(objects=canonical),decoded,now)
    msg,_=execution_occupancy(canonical,truth,tracks,now,motion_tracks=lidar,lidar_max_age=lidar_max_age)
    mark_scope(msg,source['route'],scope['following'],scope['gap_m'],rear_yield=scope.get('rear_yield',False),
        rear_wait=scope.get('rear_wait',False))
    return msg
