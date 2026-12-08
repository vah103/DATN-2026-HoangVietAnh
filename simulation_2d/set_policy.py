"""Native 2D adapter for the fixed SET method."""
from pathlib import Path
import time
import numpy as np
import pyastar2d
from common.goal_feasibility import CommonGoalFeasibility, append_jsonl
from common.native_goal_feasibility import NativeGoalFeasibility
from common.native_inputs import NATIVE_PAD, core_inputs, UnlockTimes
from methods.set import SETPlanner, build_structure, generate_structure_nodes


class SETPolicy:
    method_name = "SET"

    def __init__(self, output_dir, profile):
        self.planner = SETPlanner(profile["budget"], profile["range_m"] * 10)
        self.project_goals = profile["project_goals"]
        self.log_path = str(Path(output_dir) / "set_decisions.jsonl")
        self.decision = 0
        self.excluded_goals = []
        self.excluded_indices = set()
        self.last_kind = None
        self.last_index = None
        self.last_goal = None
        self.structure_state = None
        self.structure_cache = None

    def choose(self, tick, centers, costs, robot, grid, mapper, mean, var, reset=True):
        started = time.perf_counter()
        if reset:
            self.decision += 1
            self.excluded_goals = []
            self.excluded_indices.clear()
        points = np.asarray(centers, dtype=np.int64).reshape(-1, 2)
        costs = np.asarray(costs, dtype=np.float64)
        robot = np.asarray(robot, dtype=np.int64)
        guard = (CommonGoalFeasibility(mapper.obs_map, grid, robot, 10,
                                       min_goal_distance_m=1.0, max_offset_m=1.2)
                 if self.project_goals else
                 NativeGoalFeasibility(mapper.obs_map, grid, robot, 10,
                                       min_goal_distance_m=1.0, max_offset_m=0.0))
        projections, diagnostics = {}, []

        def project(raw):
            raw = tuple(int(x) for x in raw)
            if raw not in projections:
                q, _, diag = guard.resolve(np.asarray(raw, dtype=np.int64) + NATIVE_PAD)
                projections[raw] = None if q is None else tuple(int(x)-NATIVE_PAD for x in q)
                diagnostics.append(diag)
            return projections[raw]

        obs, mean_core, var_core, finite, robot_core, frontiers = core_inputs(
            mapper.obs_map, mean, var, grid, robot, points)
        if self.structure_cache is not None and self.structure_cache[0] == tick:
            structure = self.structure_cache[1]
            cached = True
        else:
            structure = build_structure(obs, mean_core, var_core, robot_core, 10, self.structure_state)
            self.structure_state = structure.state
            self.structure_cache = (tick, structure)
            cached = False
        proposals = generate_structure_nodes(structure)
        result = self.planner.plan(obs, mean_core, robot_core, structure, finite, frontiers, tick,
                                   structure_proposals=proposals, project=project,
                                   feas_unlock=UnlockTimes(grid, robot, 10),
                                   exclude_goals=self.excluded_goals)
        event = {"method": "SET", "tick": int(tick), "decision": self.decision,
                 "reset": reset, "structure_cached": cached,
                 "structure_s": structure.timing_s,
                 "goal_feasibility": diagnostics, "planner": result["log"]}
        self.last_goal = None
        tries = []
        for q, kind in result["goals"]:
            goal = np.asarray(q, dtype=np.int64) + NATIVE_PAD
            path = None
            if np.isfinite(grid[tuple(goal)]) and np.linalg.norm(goal-robot) >= 10:
                path = pyastar2d.astar_path(grid, robot, goal, allow_diagonal=False)
            tries.append({"rc_core": list(q), "kind": kind, "ok": path is not None,
                          "astar_cells": None if path is None else int(len(path)-1)})
            if path is not None:
                self.last_goal = goal
                self.last_kind = "set"
                self.last_index = None
                event["goal_kind"] = kind
                break
            self.excluded_goals.append(tuple(q))
        event["goal_tries"] = tries
        if self.last_goal is None:
            event["fallback"] = "no_valid_goal"
            for i in np.argsort(costs, kind="stable"):
                i = int(i)
                if i in self.excluded_indices:
                    continue
                q = project(tuple(int(x)-NATIVE_PAD for x in points[i]))
                if q is not None:
                    self.last_goal = np.asarray(q, dtype=np.int64) + NATIVE_PAD
                    self.last_index = i
                    self.last_kind = "mapex_frontier"
                    event["goal_kind"] = "mapex_frontier"
                    break
        event["goal_rc"] = None if self.last_goal is None else self.last_goal.tolist()
        event["hook_wall_s"] = time.perf_counter() - started
        append_jsonl(self.log_path, event)
        return self.last_goal

    def reject_last(self):
        if self.last_goal is None:
            raise RuntimeError("Reselection before choosing a goal")
        if self.last_kind == "set":
            self.excluded_goals.append(tuple(int(x)-NATIVE_PAD for x in self.last_goal))
        else:
            self.excluded_indices.add(self.last_index)
