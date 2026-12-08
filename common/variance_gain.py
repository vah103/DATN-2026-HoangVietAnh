"""Shared MapEx-style variance gain; aligned core frame, 250 rays, configured sensor range."""
import numpy as np
from .raycasting import MxRayVisibility

def gain_fields(obs, var):
    obs = np.asarray(obs)
    var = np.asarray(var, dtype=np.float64)
    if obs.shape != var.shape or not np.isfinite(var).all() or np.any(var < 0):
        raise ValueError("invalid variance grid")
    # Zero-weight cells cannot affect the sum or marginal union.
    gr, gc = np.nonzero((obs == 0.5) & (var > 0))
    gid = np.full(obs.shape, -1, dtype=np.int32)
    gid[gr, gc] = np.arange(len(gr), dtype=np.int32)
    return gid, gr, gc, var[gr, gc]

def variance_visibility(mean, gid, ray_range=200):
    return MxRayVisibility(mean, gid, ray_range=ray_range)
