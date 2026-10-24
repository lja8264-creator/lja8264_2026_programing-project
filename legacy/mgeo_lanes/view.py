#!/usr/bin/env python3
"""MGeo lane-boundary polylines -> ROS 2 MarkerArray; no vehicle control."""
import argparse,json,math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]

def load_lanes(folder):
    rows=json.loads((folder/'lane_boundary_set.json').read_text())
    result=[]
    for row in rows:
        pts=row.get('points',[])
        if len(pts)<2:continue
        if any(len(p)!=3 or not all(math.isfinite(float(v)) for v in p) for p in pts):
            raise ValueError('Invalid boundary coordinates: '+str(row.get('idx')))
        result.append({'id':str(row['idx']),'points':pts,'color':row.get('lane_color',['white'])[0],
                       'types':row.get('lane_type',[]),'shape':row.get('lane_shape',[])})
    if not result:raise ValueError('No lane boundaries')
    return result

def load_nodes(folder):
    groups={}
    for kind,filename in [('road','node_set.json'),('boundary','lane_node_set.json')]:
        rows=json.loads((folder/filename).read_text())
        seen=set()
        for row in rows:
            xyz=row.get('point',[])
            if len(xyz)!=3 or not all(math.isfinite(float(x)) for x in xyz):
                raise ValueError('Invalid node coordinate: '+str(row.get('idx')))
            if row['idx'] in seen:raise ValueError('Duplicate node ID: '+str(row['idx']))
            seen.add(row['idx'])
        groups[kind]=rows
    return groups

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--map',type=Path,default=ROOT/'maps/kcity_mgeo')
    p.add_argument('--export',type=Path,default=ROOT/'mgeo_lanes/lanes.json')
    p.add_argument('--export-only',action='store_true')
    args=p.parse_args();lanes=load_lanes(args.map)
    nodes=load_nodes(args.map)
    nodes_path=args.export.with_name(args.export.stem+"_nodes.json")
    nodes_path.write_text(json.dumps({"frame":"mgeo_local","nodes":nodes},ensure_ascii=False,indent=2))
    info=json.loads((args.map/'global_info.json').read_text())
    data={'format':'mgeo_boundary_polylines_v1','frame':'mgeo_local','global_coordinate_system':info.get('global_coordinate_system'),
          'local_origin_in_global':info.get('local_origin_in_global'),'lanes':lanes,
          'note':'Original points joined as polylines; not OpenPlanner routing map; no polynomial resampling'}
    args.export.write_text(json.dumps(data,ensure_ascii=False))
    print(f'{len(lanes)} boundaries, {sum(len(x["points"]) for x in lanes)} vertices. Saved {args.export}',flush=True)
    if args.export_only:return
    import rclpy
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker,MarkerArray
    from rclpy.qos import QoSProfile,DurabilityPolicy
    rclpy.init();node=rclpy.create_node('mgeo_lane_boundaries')
    pub=node.create_publisher(MarkerArray,'/mgeo/lane_boundaries',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    array=MarkerArray()
    clear=Marker();clear.action=Marker.DELETEALL;clear.header.frame_id='mgeo_local';array.markers.append(clear)
    for i,lane in enumerate(lanes):
        m=Marker();m.header.frame_id='mgeo_local';m.ns='lane_boundaries';m.id=i;m.type=Marker.LINE_STRIP
        m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.18
        m.color.r=1.;m.color.g=1.;m.color.b=0. if lane['color']=='yellow' else 1.;m.color.a=1.
        m.points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in lane['points']]
        array.markers.append(m)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    extra=[]
    for kind,color in [('road',(0.,1.,1.)),('boundary',(1.,0.,1.))]:
        dots=MarkerArray();labels=MarkerArray()
        for target in (dots,labels):
            delete=Marker();delete.header.frame_id='mgeo_local';delete.action=Marker.DELETEALL;target.markers.append(delete)
        m=Marker();m.header.frame_id='mgeo_local';m.ns=kind+'_nodes';m.id=0;m.type=Marker.POINTS
        m.pose.orientation.w=1.;m.scale.x=1.;m.scale.y=1.
        m.color.r,m.color.g,m.color.b=color;m.color.a=1.
        for i,row in enumerate(nodes[kind]):
            x,y,z=map(float,row['point']);m.points.append(Point(x=x,y=y,z=z+.1))
            label=Marker();label.header.frame_id='mgeo_local';label.ns=kind+'_node_ids';label.id=i
            label.type=Marker.TEXT_VIEW_FACING;label.pose.orientation.w=1.
            label.pose.position=Point(x=x,y=y,z=z+1.);label.scale.z=1.5
            label.color=m.color;label.text=str(row['idx']);labels.markers.append(label)
        dots.markers.append(m)
        for suffix,msg in [('',dots),('_ids',labels)]:
            publisher=node.create_publisher(MarkerArray,'/mgeo/'+kind+'_nodes'+suffix,qos)
            extra.append((publisher,msg))
    def publish_all():
        pub.publish(array)
        for publisher,msg in extra:publisher.publish(msg)
    publish_all()
    timer=node.create_timer(5.0,publish_all)
    print('Published /mgeo/lane_boundaries. Ctrl+C to close.',flush=True)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
