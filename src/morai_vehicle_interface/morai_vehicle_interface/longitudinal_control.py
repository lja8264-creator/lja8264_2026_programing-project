"""Stateless acceleration demand for the opt-in MORAI acceleration mode.

This does not encode packets, authorize driving, or replace emergency braking.
"""
import math
from numbers import Real


def acceleration_command(target_mps,actual_mps,gain=1.,max_accel=1.,max_decel=1.):
    """Return bounded P-only acceleration in m/s², with no integral memory."""
    values=(target_mps,actual_mps,gain,max_accel,max_decel)
    if any(not isinstance(v,Real) or isinstance(v,bool) or not math.isfinite(v) for v in values):
        raise ValueError('Longitudinal inputs must be finite real numbers')
    target,actual,k,accel,decel=map(float,values)
    if target<0 or actual<0 or k<=0 or accel<=0 or decel<=0:
        raise ValueError('Expected nonnegative speeds and positive gain/acceleration limits')
    return max(-decel,min(accel,k*(target-actual)))
