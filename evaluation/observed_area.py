"""Free area from SLAM occupancy and recorded time series."""
import numpy as np


def observed_area(grid, resolution_m):
    if resolution_m <= 0:
        raise ValueError("Resolution must be positive")
    return float(np.count_nonzero(np.asarray(grid) == 0)*resolution_m**2)


def area_interval(times, areas, end_s):
    """Zero-order hold on recorded SLAM samples over [0, end_s]."""
    t, a = np.asarray(times, dtype=float), np.asarray(areas, dtype=float)
    if t.ndim != 1 or t.shape != a.shape or not len(t) or not np.isfinite(t).all() or not np.isfinite(a).all() or np.any(np.diff(t) < 0) or t[0] > 0 or t[-1] < end_s or end_s <= 0:
        raise ValueError("Series must span the requested time interval")
    q = np.r_[0., t[(t > 0) & (t < end_s)], end_s]
    v = a[np.searchsorted(t, q, side="right")-1]
    return {"area_at_end_m2": float(v[-1]), "mean_area_m2": float(np.sum(v[:-1]*np.diff(q))/end_s)}
