"""MTP: multi-goal tour planning over frontier candidates.

All coordinates are in the unpadded planning grid. Expected free-cell
gain is evaluated at the raw frontier and travel at the executable goal.
FEAS is mandatory. The returned tour is advisory; execute its first
feasible goal and observe again at normal goal completion.
"""
import heapq
import numpy as np
from common.expected_gain import expected_free, gain_fields, travel_mask
from common.raycasting import MxRayVisibility
from common import grid_geometry as geo
from common.timing import Timer
from . import tour_optimizer as tr


class MTPPlanner:
    def __init__(self, horizon, ray_range):
        if horizon <= 0 or ray_range not in (120, 200):
            raise ValueError("Invalid environment horizon or sensor range")
        self.horizon = float(horizon)
        self.ray_range = int(ray_range)

    def plan(self, obs, mean, robot_rc, plan_finite, frontiers_rc, tick,
             *, projections, feas_unlock, exclude_goals=()):
        tm = Timer()
        tm.start("prep")
        obs = np.asarray(obs)
        p = expected_free(mean)
        robot = (int(robot_rc[0]), int(robot_rc[1]))
        gid, gr, gc, gw = gain_fields(obs,p)
        trav = travel_mask(obs,p,plan_finite,robot,0.5)
        dist_r = geo.bfs_distance(trav, robot)
        vis = MxRayVisibility(mean, gid, ray_range=self.ray_range)
        budget = max(0.0, self.horizon - float(tick))
        if projections is None or not callable(feas_unlock):
            raise ValueError("MTP requires goal feasibility and budget checks")
        excluded = set(tuple(int(v) for v in e) for e in exclude_goals)
        log = {"tick": int(tick), "robot_rc": list(robot), "n_gain_cells": int(len(gr)),
               "expected_unknown_free": float(gw.sum()), "budget": budget,
               "excluded_goals": [list(e) for e in sorted(excluded)],
               "method": "MTP", "candidate_set": "frontier",
               "gain_origin": "raw_frontier"}

        tm.start("candidates")
        pts = [np.asarray(f, dtype=np.int64) for f in frontiers_rc]
        kinds = [("frontier", False)] * len(pts)
        # Rank no candidates by a single-goal score. Only exact execution-coordinate
        # duplicates are collapsed; for those use the higher raw-frontier gain.
        by_goal = {}
        attempts = []
        for raw, kind in zip(pts, kinds):
            raw = tuple(int(x) for x in raw)
            q = projections.get(raw)
            if q is None or q in excluded or not (0 <= q[0] < obs.shape[0] and 0 <= q[1] < obs.shape[1]) or dist_r[q] <= 0:
                attempts.append({"raw_rc": list(raw), "selected_rc": q,
                                 "reason": "unavailable_or_excluded"})
                continue
            x = vis.gain_ids(raw)
            g = float(gw[x].sum())
            attempts.append({"raw_rc": list(raw), "selected_rc": q, "gain": g})
            prior = by_goal.get(q)
            if prior is None or g > prior[3]:
                by_goal[q] = (kind, raw, x, g)
        cands = [(q, z[0]) for q, z in by_goal.items()]
        ids = [z[2] for z in by_goal.values()]
        g0 = np.array([z[3] for z in by_goal.values()])
        t0 = np.array([geo.ticks(dist_r[q]) for q, _ in cands])
        ok = (g0 > 0.0) & (t0 < budget)
        feas_drop = []
        for i in np.flatnonzero(ok):
            nu = feas_unlock(cands[i][0])
            if nu is None or nu > budget - 1.0:
                ok[i] = False
                feas_drop.append({"min_dist_m": 1.0, "rc": list(cands[i][0]), "n_unlock": nu})
        pool = np.flatnonzero(ok).tolist()
        log.update({"raw_candidates": len(pts), "candidates": len(cands),
                    "candidate_kinds": {"frontier": len(cands)},
                    "pool": len(pool),
                    "snap_guard": {"rule": "environment_goal_feasibility",
                                   "raw_gain_projection_attempts": attempts,
                                   "exact_duplicate_count": sum("gain" in z for z in attempts)-len(cands),
                                   "pool_limit": None},
                    "positive_gain_candidates": int(np.count_nonzero(g0 > 0)),
                    "gain_origin": "raw_frontier"})
        log["feas"] = {"dropped": feas_drop, "n_dropped_final_pass": len(feas_drop)}
        if not pool:
            tm.stop()
            log.update({"timing_s": {k: round(v, 4) for k, v in tm.t.items()},
                        "planner_s": round(sum(tm.t.values()), 4), "stops": [], "J": 0.0,
                        "raycasts": vis.calls})
            return {"goals": [], "targets": [], "log": log,
                    "viz": {"tour": [], "cands": [c[0] for c in cands]}}

        # Lazy distances: the grid graph is symmetric, so a candidate's insertion only needs
        # the fields of the robot and of already-selected stops (one early-stopping BFS each).
        tm.start("distances")
        n = len(pool)
        D = np.full((n + 1, n + 1), np.nan)
        D[0, 0] = 0.0
        pts_pool = [cands[i][0] for i in pool]
        for a in range(n):
            D[0, a + 1] = D[a + 1, 0] = t0[pool[a]]
            D[a + 1, a + 1] = 0.0
        n_bfs = [0]

        def fill(k):
            if not np.isnan(D[k, 1:]).any():
                return
            dd = geo.bfs_to_targets(trav, pts_pool[k - 1], pts_pool)
            n_bfs[0] += 1
            row = np.where(dd >= 0, dd / geo.CELLS_PER_TICK, np.inf)
            D[k, 1:] = row
            D[1:, k] = row

        tm.start("select")
        covered = np.zeros(len(gr), dtype=bool)
        g = np.zeros(n + 1)
        model = tr.TourModel(D, g, t0=float(tick), T=self.horizon, budget=budget)
        order = []
        assigned = {}
        ins_pos = []

        def marginal(k):
            x = ids[pool[k - 1]]
            return float(gw[x[~covered[x]]].sum()) if len(x) else 0.0

        def ratio(k):
            gk = marginal(k)
            if gk <= 0.0:
                return None
            model.g[k] = gk
            dJ, dL, pos = tr.best_insertion(model, order, k)
            model.g[k] = 0.0
            if pos is None or dJ <= 0:
                return None
            return dJ / max(dL, 1e-6), gk, pos, dJ, dL

        heap = []
        for k in range(1, n + 1):
            r = ratio(k)
            if r is not None:
                heapq.heappush(heap, (-r[0], k))
        evals = n
        while heap and len(order) < 20:
            _, k = heapq.heappop(heap)
            r = ratio(k)
            evals += 1
            if r is None:
                continue
            if heap and r[0] < -heap[0][0] - 1e-12:
                heapq.heappush(heap, (-r[0], k))
                continue
            _, gk, pos, dJ, dL = r
            model.g[k] = gk
            order.insert(pos, k)
            ins_pos.append(int(pos))
            tm.start("distances")
            fill(k)
            tm.start("select")
            x = ids[pool[k - 1]]
            new = x[~covered[x]]
            covered[new] = True
            assigned[k] = new
        log["select"] = {"stops": len(order), "evaluations": evals, "bfs": n_bfs[0]}

        def first_rc(o):
            return list(cands[pool[o[0] - 1]][0]) if o else None
        trace = {"first_after_greedy": first_rc(order), "insert_positions": ins_pos}

        tm.start("improve")
        J_greedy = model.value(order)
        for _ in range(2):
            prev = list(order)
            order = tr.two_opt(model, order, max_rounds=1)
            order = tr.or_opt(model, order, max_rounds=2)
            if order == prev:
                break
        J_ls = model.value(order)
        trace["first_after_ls"] = first_rc(order)
        order, hk = tr.reorder_prefix(model, order, 10)
        trace["first_after_hk"] = first_rc(order)
        J, L, times = model.evaluate(order)
        tm.start("out")
        stops, goals, targets = [], [], []
        for k, tk in zip(order, times):
            q, (kind, corr) = cands[pool[k - 1]]
            stops.append({"rc": list(q), "kind": kind,
                          "g": float(model.g[k]), "t_pred": tk,
                          "cells": int(len(assigned[k]))})
            goals.append((q, kind))
            x = ids[pool[k - 1]]
            targets.append(np.stack([gr[x], gc[x]], axis=1) if len(x) else np.zeros((0, 2), int))
        tm.stop()
        log.update({"J": J, "ticks": L, "lambda": (J / L) if L > 0 else None,
                    "J_greedy": J_greedy, "J_local_search": J_ls, "hk": hk, "stops": stops,
                    "raycasts": vis.calls, "trace": trace,
                    "timing_s": {k: round(v, 4) for k, v in tm.t.items()},
                    "planner_s": round(sum(tm.t.values()), 4)})
        return {"goals": goals, "targets": targets, "log": log,
                "viz": {"tour": [list(q) for q, _ in goals], "cands": [c[0] for c in cands]}}
