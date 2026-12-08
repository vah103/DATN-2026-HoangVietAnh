"""Euclidean path length from ordered position samples."""
import numpy as np


def travel_distance(positions, meters_per_unit=1.0):
    a = np.asarray(positions, dtype=float)
    if a.ndim != 2 or a.shape[1] != 2 or not len(a) or not np.isfinite(a).all() or meters_per_unit <= 0:
        raise ValueError("Expected finite N x 2 positions")
    return float(np.linalg.norm(np.diff(a, axis=0), axis=1).sum()*meters_per_unit)
