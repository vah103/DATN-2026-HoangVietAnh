"""Bind the fixed MTP planner to native 2D goal execution.

KTH uses native goal eligibility; GD2 uses the shared goal projection.
MapEx scoring is used only as the documented fallback.
"""
from pathlib import Path
import numpy as np
import pyastar2d
from common.goal_feasibility import CommonGoalFeasibility, append_jsonl
from common.native_goal_feasibility import NativeGoalFeasibility
from common.native_inputs import NATIVE_PAD, core_inputs, UnlockTimes
from methods.mtp import MTPPlanner

class MTPPolicy:
    method_name = "MTP"
    def __init__(self, output_dir, profile):
        self.planner = MTPPlanner(profile["budget"], profile["range_m"] * 10)
        self.project_goals = profile["project_goals"]
        self.log_path = str(Path(output_dir) / "mtp_decisions.jsonl")
        self.decision = 0
        self.excluded_goals = []
        self.excluded_indices = set()
        self.last_kind = None
        self.last_index = None
        self.last_goal = None

    def choose(self, tick, centers, costs, robot, grid, mapper, mean, var, reset=True):
        if reset:
            self.decision += 1
            self.excluded_goals = []
            self.excluded_indices.clear()
        points = np.asarray(centers, dtype=np.int64).reshape(-1, 2)
        costs = np.asarray(costs, dtype=np.float64)
        guard = (CommonGoalFeasibility(mapper.obs_map, grid, robot, 10,
                                       min_goal_distance_m=1.0, max_offset_m=1.2)
                 if self.project_goals else
                 NativeGoalFeasibility(mapper.obs_map, grid, robot, 10,
                                       min_goal_distance_m=1.0, max_offset_m=0.0))
        projected, projections, diagnostics = [], {}, []
        for point in points:
            q, _, diag = guard.resolve(point)
            projected.append(q)
            diagnostics.append(diag)
            if q is not None:
                projections[tuple(int(x)-NATIVE_PAD for x in point)] = tuple(int(x)-NATIVE_PAD for x in q)
        obs, mean_core, _, finite, robot_core, frontiers = core_inputs(
            mapper.obs_map, mean, var, grid, robot, points)
        unlock = UnlockTimes(grid, robot, 10)
        result = self.planner.plan(obs, mean_core, robot_core, finite, frontiers, tick,
                                   projections=projections, feas_unlock=unlock,
                                   exclude_goals=self.excluded_goals)
        event = {"method": "MTP", "tick": int(tick), "decision": self.decision,
                 "reset": reset, "goal_feasibility": diagnostics, "planner": result["log"]}
        self.last_goal = None
        tries = []
        for q, _ in result["goals"]:
            goal = np.asarray(q, dtype=np.int64) + NATIVE_PAD
            path = None
            if np.isfinite(grid[tuple(goal)]) and np.linalg.norm(goal-robot) >= 10:
                path = pyastar2d.astar_path(grid, robot, goal, allow_diagonal=False)
            tries.append({"rc_core": list(q), "ok": path is not None})
            if path is not None:
                self.last_goal = goal
                self.last_kind = "mtp"
                self.last_index = None
                break
            self.excluded_goals.append(tuple(q))
        event["goal_tries"] = tries
        if self.last_goal is None:
            event["fallback"] = "pool_empty" if not result["goals"] else "no_valid_goal"
            for i in np.argsort(costs, kind="stable"):
                i = int(i)
                if i not in self.excluded_indices and projected[i] is not None:
                    self.last_goal = projected[i].copy()
                    self.last_index = i
                    self.last_kind = "mapex_frontier"
                    break
        event["goal_rc"] = None if self.last_goal is None else self.last_goal.tolist()
        event["goal_kind"] = None if self.last_goal is None else self.last_kind
        append_jsonl(self.log_path, event)
        return self.last_goal

    def reject_last(self):
        if self.last_goal is None:
            raise RuntimeError("Reselection before choosing a goal")
        if self.last_kind == "mtp":
            self.excluded_goals.append(tuple(int(x)-NATIVE_PAD for x in self.last_goal))
        else:
            self.excluded_indices.add(self.last_index)
