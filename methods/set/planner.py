"""SET: structure-informed exploration targeting with one fixed scoring rule.

The returned goals are ranked alternatives, not a multi-stop tour.
The execution layer commits to the first feasible goal.
"""
import numpy as np
from common.expected_gain import expected_free, gain_fields, travel_mask
from common.raycasting import MxRayVisibility
from common import grid_geometry as geo
from common.timing import Timer


class SETPlanner:
    PRIORITY = ("door", "junction", "end", "frontier")

    def __init__(self, horizon, ray_range):
        if horizon <= 0 or ray_range not in (120, 200):
            raise ValueError("Invalid environment horizon or sensor range")
        self.horizon = float(horizon)
        self.ray_range = int(ray_range)
        self.ppm = 10.0

    def _raw_candidates(self, frontiers, structure_proposals):
        """Structural nodes and frontier centers."""
        nodes, ninfo = structure_proposals
        pts, kinds = [], []
        for r, c, k in nodes:
            pts.append(np.asarray((r, c), dtype=np.int64))
            kinds.append((k, k == "junction"))
        for f in frontiers:
            pts.append(np.asarray(f, dtype=np.int64))
            kinds.append(("frontier", False))
        return pts, kinds, ninfo

    def _filter(self, pts, kinds, project, dist_r, exclude):
        """Environment feasibility and fixed 1 m priority-based thinning."""
        priority = {k:i for i,k in enumerate(self.PRIORITY)}
        order = sorted(range(len(pts)), key=lambda i: priority.get(kinds[i][0],len(priority)))
        out, attempts = [], []
        radius2 = (1.0 * self.ppm)**2
        for i in order:
            raw = tuple(int(x) for x in pts[i])
            kind = kinds[i]
            q = project(raw)
            why = "kept"
            if q is None or not (0 <= q[0] < dist_r.shape[0] and 0 <= q[1] < dist_r.shape[1]) or dist_r[q] <= 0:
                why = "unavailable"
            elif q in exclude:
                why = "excluded"
            elif any((q[0]-o[0])**2+(q[1]-o[1])**2 < radius2 or q==o for o,_,_ in out):
                why = "dedupe"
            else:
                out.append((q,kind,raw))
            attempts.append(dict(raw_rc=list(raw),selected_rc=q,kind=kind[0],reason=why))
        return out, attempts

    def plan(self, obs, mean, robot_rc, structure, plan_finite, frontiers_rc, tick,
             *, structure_proposals, project, feas_unlock, exclude_goals=()):
        tm = Timer()
        tm.start("prep")
        obs = np.asarray(obs)
        p = expected_free(mean)
        robot = (int(robot_rc[0]), int(robot_rc[1]))
        region_id = np.asarray(structure.region_id)
        gid, gr, gc, gw = gain_fields(obs,p)
        trav = travel_mask(obs,p,plan_finite,robot,0.5)
        dist_r = geo.bfs_distance(trav, robot)
        vis = MxRayVisibility(mean, gid, ray_range=self.ray_range)
        budget = max(0.0, self.horizon - float(tick))
        if not callable(project) or not callable(feas_unlock):
            raise ValueError("SET requires goal feasibility and budget checks")
        excluded = set(tuple(int(v) for v in e) for e in exclude_goals)
        log = {"tick": int(tick), "robot_rc": list(robot), "n_gain_cells": int(len(gr)),
               "expected_unknown_free": float(gw.sum()), "budget": budget,
               "excluded_goals": [list(e) for e in sorted(excluded)]}

        tm.start("candidates")
        if structure_proposals is None:
            raise ValueError("Structure proposals required")
        pts, kinds, node_info = self._raw_candidates(frontiers_rc, structure_proposals)
        keep = [i for i, (q, k) in enumerate(zip(pts, kinds))
                if k[0] == "frontier" or obs[int(q[0]), int(q[1])] == 0]
        node_info = dict(node_info, dropped_unobserved=len(pts) - len(keep))
        pts = [pts[i] for i in keep]; kinds = [kinds[i] for i in keep]
        cands, attempts = self._filter(pts,kinds,project,dist_r,excluded)
        tm.start("visibility")
        ids = [vis.gain_ids(raw) for q,_,raw in cands]
        g0 = np.array([float(gw[x].sum()) for x in ids])
        t0 = np.array([geo.ticks(dist_r[q]) for q,_,_ in cands])
        ok = (g0 > 0) & (t0 > 0) & (t0 < budget)
        feas_drop = []
        for i in np.flatnonzero(ok):
            nu = feas_unlock(cands[i][0])
            if nu is None or nu > budget - 1.0:
                ok[i] = False
                feas_drop.append(dict(rc=list(cands[i][0]),n_unlock=nu))
        order_pool = np.flatnonzero(ok)
        pool = order_pool[np.argsort(-(g0[order_pool]/t0[order_pool]),kind="stable")].tolist()
        kc = {}
        for _,(k,_),_ in cands:
            kc[k] = kc.get(k,0)+1
        log.update({"method":"SET","visibility":"probabilistic_raycast",
                    "gain_origin":"raw_node_or_frontier","raw_candidates":len(pts),
                    "candidates":len(cands),"candidate_kinds":kc,
                    "min_dist_relaxed":False,"structure":node_info,"pool":len(pool),
                    "candidate_filter":attempts,"pool_limit":None,
                    "feas":{"rule":"n_unlock <= R - 1","dropped":feas_drop}})
        if not pool:
            tm.stop()
            log.update({"timing_s": {k: round(v, 4) for k, v in tm.t.items()},
                        "planner_s": round(sum(tm.t.values()), 4), "stops": []})
            return {"goals": [], "targets": [], "log": log,
                    "viz": {"tour": [], "cands": [c[0] for c in cands]}}

        tm.start("select")
        order = list(range(1, len(pool) + 1))          # pool is already sorted by gain / travel time
        log["select"] = {"rule": "argmax g/t", "T0": 0.0}
        cls_of = {int(r["id"]): r.get("cls") for r in structure.regions}
        tm.start("out")
        stops, goals, targets, tpreds = [], [], [], []
        for k in order:
            tpreds.append(float(t0[pool[k - 1]]))
            q, (kind, corr), raw = cands[pool[k - 1]]
            x = ids[pool[k - 1]]
            stops.append({"rc": list(q), "raw_rc": list(raw), "kind": kind, "g": float(g0[pool[k - 1]]), "t_pred": float(t0[pool[k - 1]]),
                          "ratio": float(g0[pool[k - 1]] / (t0[pool[k - 1]])),
                          "region_at": int(region_id[q]) if region_id[q] >= 0 else None,
                          "region_cls": cls_of.get(int(region_id[q])) if region_id[q] >= 0 else None})
            goals.append((q, kind))
            targets.append(np.stack([gr[x], gc[x]], axis=1) if len(x) else np.zeros((0, 2), int))
        tm.stop()
        log.update({"stops": stops[:10], "goal_kind": stops[0]["kind"] if stops else None,
                    "goal_region_cls": stops[0]["region_cls"] if stops else None,
                    "raycasts": vis.calls,
                    "timing_s": {k: round(v, 4) for k, v in tm.t.items()},
                    "planner_s": round(sum(tm.t.values()), 4)})
        return {"goals": goals, "targets": targets, "t_pred": tpreds, "log": log,
                "viz": {"tour": [list(q) for q, _ in goals[:1]], "cands": [c[0] for c in cands]}}
