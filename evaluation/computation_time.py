"""Goal-selection latency excluding LaMa prediction."""
import numpy as np


def computation_summary(selection_seconds):
    a = np.asarray(selection_seconds, dtype=float)
    if a.ndim != 1 or not np.isfinite(a).all() or np.any(a < 0):
        raise ValueError("Invalid durations")
    return {"decisions": len(a), "mean_s": float(a.mean()) if len(a) else None,
            "median_s": float(np.median(a)) if len(a) else None,
            "total_s": float(a.sum()) if len(a) else None}
