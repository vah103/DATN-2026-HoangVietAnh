"""Budget-constrained tour objective and order improvement."""
import numpy as np
from numba import njit

INF = float("inf")

class TourModel(object):
    def __init__(self, D, g, s=None, off=None, t0=0.0, T=1000.0, budget=None):
        self.D = np.asarray(D, dtype=np.float64)
        n = self.D.shape[0]
        self.g = np.zeros(n) if g is None else np.asarray(g, dtype=np.float64)
        self.s = np.zeros(n) if s is None else np.asarray(s, dtype=np.float64)
        self.off = np.zeros(n) if off is None else np.asarray(off, dtype=np.float64)
        self.t0 = float(t0)
        self.T = float(T)
        self.budget = INF if budget is None else float(budget)

    def evaluate(self, order):
        """(J, duration, gain_times) of visiting `order` (node ids >= 1) from start 0."""
        t = self.t0
        prev = 0
        J = 0.0
        times = []
        for k in order:
            d = self.D[prev, k]
            if not np.isfinite(d):
                return -INF, INF, times
            arrive = t + d
            tk = arrive + self.off[k]
            times.append(tk)
            J += self.g[k] * max(0.0, self.T - tk)
            t = arrive + self.s[k]
            prev = k
        return J, t - self.t0, times

    def value(self, order):
        J, dur, _ = self.evaluate(order)
        if dur > self.budget + 1e-9:
            return -INF
        return J


def best_insertion(model, order, k):
    """Best position to insert node k: (delta_J, delta_duration, pos)."""
    J0, dur0, _ = model.evaluate(order)
    best = (-INF, INF, None)
    for pos in range(len(order) + 1):
        cand = order[:pos] + [k] + order[pos:]
        J, dur, _ = model.evaluate(cand)
        if dur > model.budget + 1e-9 or not np.isfinite(J):
            continue
        if J - J0 > best[0]:
            best = (J - J0, dur - dur0, pos)
    return best


def two_opt(model, order, max_rounds=50):
    order = list(order)
    best = model.value(order)
    for _ in range(max_rounds):
        improved = False
        for i in range(len(order) - 1):
            for j in range(i + 1, len(order)):
                cand = order[:i] + order[i:j + 1][::-1] + order[j + 1:]
                v = model.value(cand)
                if v > best + 1e-9:
                    order, best, improved = cand, v, True
        if not improved:
            break
    return order


def or_opt(model, order, max_seg=3, max_rounds=50):
    order = list(order)
    best = model.value(order)
    for _ in range(max_rounds):
        improved = False
        for L in range(1, max_seg + 1):
            for i in range(0, len(order) - L + 1):
                seg = order[i:i + L]
                rest = order[:i] + order[i + L:]
                for p in range(len(rest) + 1):
                    if p == i:
                        continue
                    for s in (seg, seg[::-1]) if L > 1 else (seg,):
                        cand = rest[:p] + s + rest[p:]
                        v = model.value(cand)
                        if v > best + 1e-9:
                            order, best, improved = cand, v, True
                            break
                    if improved:
                        break
                if improved:
                    break
            if improved:
                break
        if not improved:
            break
    return order


@njit(cache=True)
def _hk_prefix(D, g, wtail, tailc):
    """Order all n prefix nodes (start = index n) minimising
       sum_i g_i a_i + W_tail * a_end + tailc[end]   (a = arrival time from start).
    V(S, j) = sum_{i in S} g_i a_i + W_rest(S) a_j;  V(S+k, k) = V(S, j) + W_rest(S) D[j,k]."""
    n = len(g)
    M = 1 << n
    Wp = np.zeros(M)
    for m in range(1, M):
        low = m & (-m)
        b = 0
        while (1 << b) != low:
            b += 1
        Wp[m] = Wp[m ^ low] + g[b]
    Wall = Wp[M - 1] + wtail
    V = np.full((M, n), np.inf)
    P = np.full((M, n), -1, dtype=np.int64)
    for k in range(n):
        if np.isfinite(D[n, k]):
            V[1 << k, k] = Wall * D[n, k]
    for m in range(1, M):
        wrest = Wall - Wp[m]
        for j in range(n):
            v = V[m, j]
            if not np.isfinite(v):
                continue
            for k in range(n):
                if (m >> k) & 1:
                    continue
                d = D[j, k]
                if not np.isfinite(d):
                    continue
                nv = v + wrest * d
                m2 = m | (1 << k)
                if nv < V[m2, k]:
                    V[m2, k] = nv
                    P[m2, k] = j
    best = np.inf
    be = -1
    for e in range(n):
        tot = V[M - 1, e] + tailc[e]
        if tot < best:
            best = tot
            be = e
    order = np.full(n, -1, dtype=np.int64)
    m = M - 1
    j = be
    for pos in range(n - 1, -1, -1):
        order[pos] = j
        pj = P[m, j]
        m ^= (1 << j)
        j = pj
    return order, best


def reorder_prefix(model, order, k=10):
    """Exact re-ordering of the first <= k stops of `order`, tail kept in its order.
    Returns the new order if it does not lower the (clipped, budgeted) J, else `order`."""
    order = list(order)
    p = min(k, len(order))
    if p < 2:
        return order, {"hk_prefix": p, "improved": False}
    pre, tail = order[:p], order[p:]
    D = np.full((p + 1, p + 1), np.inf)
    idx = pre + [0]
    for a in range(p + 1):
        for b in range(p + 1):
            D[a, b] = model.D[idx[a], idx[b]]
    g = model.g[pre].astype(np.float64)
    wtail = float(sum(model.g[t] for t in tail))
    tailc = np.zeros(p)
    for e in range(p):
        # sum_tail g * (arrival relative to leaving pre[e]), tail order fixed
        t, prev, c = 0.0, pre[e], 0.0
        for x in tail:
            t += model.D[prev, x]
            c += model.g[x] * t
            prev = x
        tailc[e] = c if np.isfinite(c) else np.inf
    perm, _ = _hk_prefix(D, g, wtail, tailc)
    new = [pre[int(i)] for i in perm] + tail
    v0, v1 = model.value(order), model.value(new)
    if v1 > v0 + 1e-9:
        return new, {"hk_prefix": p, "improved": True, "dJ": v1 - v0}
    return order, {"hk_prefix": p, "improved": False}
