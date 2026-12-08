"""Native padded-grid alignment and arrival-budget checks."""
import time
import numpy as np
import pyastar2d

NATIVE_PAD = 500
UNLOCK_M = 1.0
STEP_CELLS = 3

def centered_padding(n, divisor=16):
    total = (divisor - int(n) % divisor) % divisor
    return total // 2, total - total // 2


def core_inputs(obs_full, mean_map, var_map, grid, robot, centers, pad=NATIVE_PAD):
    """Crop native padded arrays to the CORE frame used by the planner."""
    H, W = obs_full.shape
    h, w = H - 2 * pad, W - 2 * pad
    obs = np.asarray(obs_full[pad:pad + h, pad:pad + w], dtype=np.float32)
    m = np.asarray(mean_map)
    v = var_map.detach().cpu().numpy() if hasattr(var_map, "detach") else np.asarray(var_map)
    m, v = np.squeeze(m), np.squeeze(v)
    y = pad + centered_padding(H)[0]
    x = pad + centered_padding(W)[0]
    mean = np.asarray(m[y:y + h, x:x + w], dtype=np.float32)
    var = np.asarray(v[y:y + h, x:x + w], dtype=np.float32)
    if mean.shape != obs.shape or var.shape != obs.shape:
        raise ValueError("core crop mismatch %s %s %s" % (obs.shape, mean.shape, var.shape))
    plan_finite = np.isfinite(np.asarray(grid)[pad:pad + h, pad:pad + w])
    rob = (int(robot[0]) - pad, int(robot[1]) - pad)
    fr = []
    for p in np.asarray(centers, dtype=np.int64).reshape(-1, 2):
        q = (int(p[0]) - pad, int(p[1]) - pad)
        if 0 <= q[0] < h and 0 <= q[1] < w:
            fr.append(q)
    return obs, mean, var, plan_finite, rob, fr


def unlock_ticks(path, goal, ppm):
    """ticks until the native loop unlocks `goal` along a STATIC A* path (path[0] = robot):
    first k >= 1 with ||path[min(3k, L)] - goal|| < UNLOCK_M * ppm."""
    L = len(path) - 1
    g = np.asarray(goal, dtype=np.float64)
    k = 0
    while True:
        k += 1
        q = np.asarray(path[min(STEP_CELLS * k, L)], dtype=np.float64)
        if float(np.linalg.norm(q - g)) < UNLOCK_M * ppm:
            return k
        if STEP_CELLS * k >= L:
            return None


class UnlockTimes(object):
    """cached native A* + unlock ticks from one robot pose on one grid; keys are CORE cells."""

    def __init__(self, grid, robot, ppm):
        self.grid, self.robot, self.ppm = grid, np.asarray(robot, dtype=np.int64), float(ppm)
        self.cache = {}
        self.secs = 0.0

    def info(self, q_core):
        q = (int(q_core[0]), int(q_core[1]))
        if q not in self.cache:
            t0 = time.perf_counter()
            g = np.array([q[0] + NATIVE_PAD, q[1] + NATIVE_PAD], dtype=np.int64)
            path = None
            if np.isfinite(self.grid[g[0], g[1]]):
                path = pyastar2d.astar_path(self.grid, self.robot, g, allow_diagonal=False)
            self.cache[q] = (None, None) if path is None else (int(len(path) - 1), unlock_ticks(path, g, self.ppm))
            self.secs += time.perf_counter() - t0
        return self.cache[q]

    def __call__(self, q_core):
        return self.info(q_core)[1]
