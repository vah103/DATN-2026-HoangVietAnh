"""Coverage over ground-truth free cells."""
import numpy as np
from scipy.ndimage import label


def reachable_free(ground_truth, start_rc):
    free = np.asarray(ground_truth) == 0
    components, _ = label(free)
    r, c = map(int, start_rc)
    if not (0 <= r < free.shape[0] and 0 <= c < free.shape[1]) or not free[r, c]:
        raise ValueError("Start must be a ground-truth free cell")
    return components == components[r, c]


def coverage(observed, ground_truth, scope=None):
    obs, gt = np.asarray(observed), np.asarray(ground_truth)
    if obs.ndim != 2 or obs.shape != gt.shape:
        raise ValueError("Expected aligned 2D grids")
    free = gt == 0
    if scope is not None:
        scope = np.asarray(scope, dtype=bool)
        if scope.shape != gt.shape:
            raise ValueError("Scope shape mismatch")
        free &= scope
    n = int(free.sum())
    if not n:
        raise ValueError("No ground-truth free cells in scope")
    return float(np.count_nonzero((obs == 0) & free)) / n


def fixed_horizon(curve, budget):
    a = np.asarray(curve, dtype=float)
    if a.ndim != 1 or not len(a) or budget < len(a) or not np.isfinite(a).all() or np.any((a < 0) | (a > 1)):
        raise ValueError("Invalid coverage series or budget")
    return np.pad(a, (0, budget-len(a)), mode="edge")
