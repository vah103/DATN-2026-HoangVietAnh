# -*- coding: utf-8 -*-
"""Common, method-agnostic geometric feasibility adapter for GD2 native 2D.

It never reads GT, LaMa predictions, method scores, or method planner internals.
The caller supplies goals in its own native priority order. This module either:
  (1) keeps the requested goal unchanged when it is already executable, or
  (2) projects it to the nearest observed-free, inflation-safe, A*-reachable
      approach point within max_offset_m, with line of sight to the requested goal,
  (3) rejects it so the caller can try the next goal in its own order.

Unknown is treated as non-traversable by the shared run configuration
(unknown_as_occ=True); the observed-free mask is checked independently.
"""
import json
import numpy as np
import pyastar2d
from scipy.ndimage import label, generate_binary_structure


def _jsonable(x):
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return _jsonable(x.tolist())
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.floating, float)):
        v = float(x)
        return v if np.isfinite(v) else None
    if isinstance(x, (np.bool_,)):
        return bool(x)
    return x


def append_jsonl(path, event):
    with open(path, "a") as f:
        f.write(json.dumps(_jsonable(event), sort_keys=True) + "\n")


def _has_visible_segment(observed, start, end):
    """Reject a substitute viewpoint if a known occupied cell blocks the sightline."""
    n = max(abs(int(end[0]) - int(start[0])),
            abs(int(end[1]) - int(start[1])))
    if n <= 0:
        return True
    yy = np.rint(np.linspace(float(start[0]), float(end[0]), n + 1)).astype(np.int64)
    xx = np.rint(np.linspace(float(start[1]), float(end[1]), n + 1)).astype(np.int64)
    return bool(np.all(observed[yy, xx] != 1.0))


class CommonGoalFeasibility(object):
    """One decision-time feasibility snapshot shared by MapEx, MTP and SET."""

    def __init__(self, observed, cost_grid, robot, ppm,
                 min_goal_distance_m=1.0, max_offset_m=1.2):
        self.observed = np.asarray(observed)
        self.grid = np.asarray(cost_grid)
        self.robot = np.asarray(robot, dtype=np.int64).reshape(2)
        self.ppm = float(ppm)
        self.min_goal_distance_px = max(1, int(round(float(min_goal_distance_m) * self.ppm)))
        self.max_offset_px = max(0, int(round(float(max_offset_m) * self.ppm)))
        if self.observed.shape != self.grid.shape:
            raise ValueError("observed map and planning grid shape mismatch")
        self.finite = np.isfinite(self.grid)
        self.safe = (self.observed == 0.0) & self.finite
        self.reachable = np.zeros(self.grid.shape, dtype=bool)
        self.robot_valid = False
        r, c = int(self.robot[0]), int(self.robot[1])
        if 0 <= r < self.grid.shape[0] and 0 <= c < self.grid.shape[1] and self.finite[r, c]:
            labels, _ = label(self.finite, structure=generate_binary_structure(2, 1))
            component = int(labels[r, c])
            if component > 0:
                self.reachable = (labels == component)
                self.safe &= self.reachable
                self.robot_valid = True
        if not self.robot_valid:
            self.safe[:] = False

    def _inside(self, point):
        r, c = int(point[0]), int(point[1])
        return 0 <= r < self.grid.shape[0] and 0 <= c < self.grid.shape[1]

    def _path(self, point):
        return pyastar2d.astar_path(
            self.grid, self.robot, np.asarray(point, dtype=np.int64),
            allow_diagonal=False)

    def resolve(self, requested_goal):
        """Return (selected_goal, A*_path, diagnostic); selected_goal=None if rejected."""
        raw = np.asarray(requested_goal, dtype=np.int64).reshape(2)
        raw_list = [int(raw[0]), int(raw[1])]
        diag = {
            "requested_rc": raw_list,
            "selected_rc": None,
            "result": "rejected",
            "reason": None,
            "replaced": False,
            "offset_cells": None,
            "local_candidates": 0,
            "los_rejected": 0,
            "astar_rejected": 0,
            "path_cells": None
        }
        if not self.robot_valid:
            diag["reason"] = "robot_not_in_traversable_component"
            return None, None, diag
        if not self._inside(raw):
            diag["reason"] = "goal_outside_grid"
            return None, None, diag

        min_d2 = float(self.min_goal_distance_px * self.min_goal_distance_px)
        d2_robot = float(np.sum((raw - self.robot) ** 2))
        raw_safe = bool(self.safe[int(raw[0]), int(raw[1])])
        if raw_safe and d2_robot >= min_d2:
            path = self._path(raw)
            if path is not None:
                diag.update({
                    "selected_rc": raw_list,
                    "result": "unchanged",
                    "reason": "already_feasible",
                    "path_cells": int(len(path) - 1)
                })
                return raw.copy(), path, diag
            diag["reason"] = "no_astar_path"
        elif not raw_safe:
            diag["reason"] = "not_observed_free_or_inflation_blocked"
        else:
            diag["reason"] = "too_close_to_robot"

        rad = int(self.max_offset_px)
        r0 = max(0, int(raw[0]) - rad)
        r1 = min(self.grid.shape[0], int(raw[0]) + rad + 1)
        c0 = max(0, int(raw[1]) - rad)
        c1 = min(self.grid.shape[1], int(raw[1]) + rad + 1)
        if r0 >= r1 or c0 >= c1:
            diag["reason"] = "no_local_safe_approach"
            return None, None, diag

        yy, xx = np.ogrid[r0:r1, c0:c1]
        near = ((yy - int(raw[0])) ** 2 + (xx - int(raw[1])) ** 2) <= rad ** 2
        away = ((yy - int(self.robot[0])) ** 2 +
                (xx - int(self.robot[1])) ** 2) >= min_d2
        local = self.safe[r0:r1, c0:c1] & near & away
        rr, cc = np.where(local)
        points = np.column_stack((rr + r0, cc + c0)).astype(np.int64)
        diag["local_candidates"] = int(len(points))
        if len(points) == 0:
            diag["reason"] = "no_local_safe_approach"
            return None, None, diag

        dist2 = np.sum((points - raw.reshape(1, 2)) ** 2, axis=1)
        # np.where returns row-major order; stable sorting makes equal-distance ties deterministic.
        order = np.argsort(dist2, kind="stable")
        for idx in order:
            alt = points[int(idx)]
            if not _has_visible_segment(self.observed, alt, raw):
                diag["los_rejected"] += 1
                continue
            path = self._path(alt)
            if path is None:
                diag["astar_rejected"] += 1
                continue
            selected = [int(alt[0]), int(alt[1])]
            offset = float(np.sqrt(float(dist2[int(idx)])))
            diag.update({
                "selected_rc": selected,
                "result": "projected_safe_approach",
                "reason": diag["reason"],
                "replaced": True,
                "offset_cells": offset,
                "path_cells": int(len(path) - 1)
            })
            return alt.copy(), path, diag

        diag["reason"] = "no_los_and_astar_safe_approach"
        return None, None, diag

    def select_ranked(self, centers, scores, excluded=None):
        """Try candidates in the caller's original stable score order; never re-score."""
        points = np.asarray(centers, dtype=np.int64).reshape(-1, 2)
        values = np.asarray(scores, dtype=np.float64).reshape(-1)
        if len(points) != len(values):
            raise ValueError("frontier center / score length mismatch")
        excluded = set(excluded or ())
        attempts = []
        for i in np.argsort(values, kind="stable"):
            i = int(i)
            if i in excluded:
                continue
            selected, path, goal_diag = self.resolve(points[i])
            attempts.append({
                "candidate_index": i,
                "score": float(values[i]),
                "goal": goal_diag
            })
            if selected is not None:
                return selected, i, path, {
                    "rule": "COMMON_GOAL_FEASIBILITY_V1",
                    "attempts": attempts,
                    "selected_candidate_index": i,
                    "selected_original_rc": points[i].tolist(),
                    "selected_rc": selected.tolist()
                }
        return None, None, None, {
            "rule": "COMMON_GOAL_FEASIBILITY_V1",
            "attempts": attempts,
            "selected_candidate_index": None,
            "selected_original_rc": None,
            "selected_rc": None
        }
