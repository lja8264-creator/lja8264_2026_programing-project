"""Snapshot-local validation work sharing, never a cross-frame permission."""
from types import MappingProxyType
import numpy as np


def policy_key(cfg):
    return tuple(getattr(cfg, name, None) for name in (
        'front', 'rear', 'half_width', 'margin', 'step', 'wheelbase',
        'max_steer_deg', 'steering_command_limit', 'max_curvature',
        'cruise_mps', 'fixed_cruise_speed', 'continuous_polygon_sweep'))


class ValidationBatch:
    def __init__(self, owner, pose, objects):
        self.pose = np.array(pose, dtype=float, copy=True)
        self.pose.flags.writeable = False
        self.policy = policy_key(owner.cfg)
        self.road = owner.road
        immutable = []
        for ob in objects:
            item = dict(ob)
            item.pop('_sweep_polygon', None)
            for key in ('center', 'size', 'polygon', 'velocity'):
                if item.get(key) is not None:
                    array = np.array(item[key], dtype=float, copy=True)
                    array.flags.writeable = False
                    item[key] = array
            immutable.append(MappingProxyType(item))
        self.objects = tuple(immutable)
        self.paths = {}
        self.trajectories = {}
        self.dynamic = any(np.linalg.norm(ob.get('velocity', [0., 0.])) > 1e-6
                           or ob.get('velocity_uncertainty', 0.) > 0.
                           or abs(ob.get('turn_rate', 0.)) > 1e-6
                           for ob in self.objects)
        self.body_collision = None
        self.body_onroad = None
        self.stats = dict(path_requests=0, path_checks=0, path_cache_hits=0,
                          current_collision_checks=0, current_road_checks=0,
                          trajectory_checks=0, trajectory_cache_hits=0)

    def matches(self, owner, pose, objects):
        return (objects is self.objects and owner.road is self.road
                and policy_key(owner.cfg) == self.policy
                and np.array_equal(pose, self.pose))

    @staticmethod
    def geometry_key(xy, yaw):
        xy, yaw = np.asarray(xy), np.asarray(yaw)
        return (xy.shape, xy.dtype.str, xy.tobytes(), yaw.shape, yaw.dtype.str,
                yaw.tobytes())

    @classmethod
    def path_key(cls, path):
        if path is None:return None
        # Exact bytes, dtype, shape and every validation-affecting path flag.
        # Editing even one point creates a different validation request.
        return (*cls.geometry_key(path['xy'], path['yaw']), bool(path.get('global_follow')),
                bool(path.get('swept_rejoin')), bool(path.get('close_recovery')))

    def trajectory_key(self, xy, yaw, cfg, speed):
        geometry = self.geometry_key(xy, yaw)
        policy = tuple(getattr(cfg, name, None) for name in (
            'front', 'rear', 'half_width', 'margin', 'step', 'continuous_polygon_sweep'))
        # Only a genuinely static snapshot is independent of arrival speed.
        motion = (cfg.cruise_mps, cfg.fixed_cruise_speed, speed) if self.dynamic else ()
        return geometry, policy, motion
