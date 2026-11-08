"""Optional exact union-of-polygons envelope for full parking maneuvers."""
import math
import numpy as np


class DrivableRegion:
    def __init__(self,config,bay):
        try:import shapely
        except ImportError as error:
            raise RuntimeError("Full maneuvers require: pip install -e './rear_parking[maneuver]'") from error
        self.shapely=shapely;self.margin=float(config['simulation'].get('drivable_margin_m',.02))
        if not math.isfinite(self.margin) or self.margin<0:raise ValueError('Invalid drivable margin')
        points=[*config['layout'].get('aisle_polygons',[]),bay['polygon']]
        if len(points)<2:raise ValueError('Need configured aisles and target polygon')
        polygons=[shapely.Polygon(p) for p in points]
        if any(p.is_empty or not p.is_valid for p in polygons):raise ValueError('Invalid configured drivable polygon')
        self.region=shapely.union_all(polygons);shapely.prepare(self.region)
        segments=[]
        for part in shapely.get_parts(self.region):
            for ring in [part.exterior,*part.interiors]:
                coordinates=np.asarray(ring.coords)
                segments.extend([[a,b] for a,b in zip(coordinates,coordinates[1:]) if np.linalg.norm(b-a)>1e-10])
        self.segments=np.asarray(segments,float)

    def covers_many(self,bodies,padding=0.):
        s=self.shapely;polygons=s.polygons(np.asarray(bodies,float))
        radius=self.margin+padding
        if radius:
            # Circumscribe the Euclidean movement disk, compensating for the
            # polygonal approximation of round buffers (8 segments/quadrant).
            polygons=s.buffer(polygons,radius/math.cos(math.pi/32),quad_segs=8)
        return np.asarray(s.covers(self.region,polygons),bool)

    def covers(self,body,padding=0.):return bool(self.covers_many(np.asarray(body)[None],padding)[0])
