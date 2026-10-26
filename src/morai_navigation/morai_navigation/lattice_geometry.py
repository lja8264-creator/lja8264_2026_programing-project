"""Shared Frenet quintic connection, in metres/radians, with no ROS dependency."""
import numpy as np


def frenet_curve(samples,positions,reference_yaw,lateral,slope,target,transition,initial_curvature=0.):
    a0=lateral;a1=slope*transition
    a2=.5*initial_curvature*transition**2*(1+slope**2)**1.5
    a3,a4,a5=np.linalg.solve(np.array([[1.,1.,1.],[3.,4.,5.],[6.,12.,20.]]),
                            np.array([target-a0-a1-a2,-a1-2*a2,-2*a2]))
    u=np.clip(np.asarray(samples)/transition,0.,1.)
    offset=a0+a1*u+a2*u**2+a3*u**3+a4*u**4+a5*u**5
    normals=np.column_stack([-np.sin(reference_yaw),np.cos(reference_yaw)])
    return positions+normals*offset[:,None]
