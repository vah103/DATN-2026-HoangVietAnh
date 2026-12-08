"""First tick reaching each coverage threshold."""
import numpy as np


def time_to_threshold(curve, threshold):
    a = np.asarray(curve, dtype=float)
    if a.ndim != 1 or not len(a) or not np.isfinite(a).all() or not 0 <= threshold <= 1:
        raise ValueError("Invalid series or threshold")
    hits = np.flatnonzero(a >= threshold)
    return int(hits[0]) if len(hits) else None


def thresholds(curve, percentages=(50, 70, 80, 90, 95, 99)):
    return {"t%d" % p: time_to_threshold(curve, p/100.0) for p in percentages}
