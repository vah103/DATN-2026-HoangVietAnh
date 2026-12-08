"""Native 2D execution of the fixed MapEx baseline."""
import argparse
import time
import json
from pathlib import Path
import albumentations as A
import cv2
import numpy as np
import pyastar2d
from omegaconf import OmegaConf
from common import simple_mask_utils as smu, sim_utils
from common.prediction import predict_three_models_cropped
from common.lama_pred_utils import load_lama_model, get_lama_transform
from common.goal_feasibility import CommonGoalFeasibility, append_jsonl
from common.decision_logger import PlainRecorder
from methods.mapex.planner import score_frontiers

# The two profiles differ only in environment and native goal execution.
PROFILES = {
    "kth": {"budget": 1000, "range_m": 20, "inflation": 3, "project_goals": False},
    "gd2": {"budget": 500, "range_m": 12, "inflation": 7, "project_goals": True},
}
PPM = 10
PAD = 500
STEP_CELLS = 3

def status(path, start_time, tick, complete, reason):
    path.write_text(json.dumps(dict(start_time=start_time, cur_step=tick,
        mission_complete=complete, fail_reason=reason,
        last_exp_time_s=time.time()-start_time)))

def valid_goal(goal, grid, robot):
    return (goal is not None and grid[tuple(goal)] != np.inf
            and np.linalg.norm(goal-robot) >= PPM)

def reselect(centers, costs):
    i = np.argmin(costs)
    centers, costs = np.delete(centers, i, axis=0), np.delete(costs, i, axis=0)
    return centers, costs, centers[np.argmin(costs)] if len(centers) else None

def run(map_path, start_rc, output_dir, models_dir, environment, device="cpu", *, policy_factory=None, pathwise_scorer=None, max_steps=None):
    if pathwise_scorer is not None and policy_factory is not None:
        raise ValueError("Select one exploration method")
    profile = PROFILES[environment]
    if max_steps is not None and not 1 <= max_steps <= profile["budget"]:
        raise ValueError("Invalid smoke-test step limit")
    lidar = OmegaConf.create(dict(laser_range_m=profile["range_m"], num_laser=2500,
                                 pixel_per_meter=PPM, dilate_diam_for_planning=profile["inflation"]))
    core = np.load(str(map_path), allow_pickle=False)
    if core.ndim != 2 or not np.isin(core, [0, 1]).all():
        raise ValueError("Expected a binary 2D ground-truth occupancy grid")
    rc = np.asarray(start_rc, dtype=np.int64)
    if rc.shape != (2,) or not (0 <= rc[0] < core.shape[0] and 0 <= rc[1] < core.shape[1]) or core[tuple(rc)] != 0:
        raise ValueError("Start must be a free cell in core row/column coordinates")
    models = [load_lama_model(str(models_dir / ("train_%d" % i)), device=device) for i in (1, 2, 3)]
    transform = get_lama_transform("default_map_eval", (512, 512))
    output_dir = Path(output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=False)
    global_obs = output_dir / "global_obs"
    global_obs.mkdir()
    mission = output_dir / "mission_status.json"
    started = time.time()
    mapper = sim_utils.Mapper(np.pad(core, PAD, mode="constant", constant_values=0),
                             lidar, use_distance_transform_for_planning=True)
    frontier = sim_utils.FrontierPlanner(score_mode="visvarprob")
    robot = rc + PAD
    mapper.observe_and_accumulate_given_pose(robot)
    poses = np.atleast_2d(robot)
    ph = ((-mapper.gt_map.shape[0]) % 16) // 2
    pw = ((-mapper.gt_map.shape[1]) % 16) // 2
    cv2.imwrite(str(output_dir / "gt_map.png"), smu.convert_01_single_channel_to_0_255_3_channel(mapper.gt_map))
    odom = output_dir / "odom.npy"
    np.save(str(odom), poses)
    policy = None if policy_factory is None else policy_factory(output_dir, profile)
    method = "PIPE" if pathwise_scorer is not None else ("MapEx" if policy is None else policy.method_name)
    log = PlainRecorder(str(output_dir), method=method)
    goal = None
    status(mission, started, 0, False, "")
    for t in range(profile["budget"] if max_steps is None else max_steps):
        tick_start = time.time()
        if t == 0:
            raw, _, _ = frontier.get_frontier_centers_given_obs_map(mapper.obs_map)
        if len(raw) == 0:
            status(mission, started, t, True, "MAPEX_NO_FRONTIER_PLANNER_TERMINAL_NOT_GT")
            return
        grid = mapper.get_inflated_planning_maps(unknown_as_occ=True)
        if goal is not None and np.linalg.norm(goal-robot) < PPM:
            goal = None
        path = None
        need_new = not valid_goal(goal, grid, robot)
        if policy is None and profile["project_goals"] and not need_new:
            path = pyastar2d.astar_path(grid, robot, goal, allow_diagonal=False)
            need_new = path is None
        if need_new:
            pred_start = time.time()
            padded_obs = A.PadIfNeeded(min_height=None, min_width=None, pad_height_divisor=16,
                pad_width_divisor=16, border_mode=cv2.BORDER_CONSTANT, value=0)(image=mapper.obs_map)["image"]
            _, mean, var, _ = predict_three_models_cropped(mapper.obs_map, models, transform, padded_obs,
                                                          device=device, native_pad=PAD)
            raw, _, _ = frontier.get_frontier_centers_given_obs_map(mapper.obs_map)
            if len(raw) == 0:
                status(mission, started, t, True, "MAPEX_NO_SELECTABLE_FRONTIER_NOT_GT")
                return
            if pathwise_scorer is not None:
                # Resolve the actual executable endpoint before scoring its path.
                # GD2 uses the same feasibility adapter as the other methods.
                candidates = raw
                projections = []
                if profile["project_goals"]:
                    guard = CommonGoalFeasibility(mapper.obs_map, grid, robot, PPM,
                                                 min_goal_distance_m=1, max_offset_m=1.2)
                    unique = {}
                    for q in raw:
                        target, _, diag = guard.resolve(q)
                        projections.append(diag)
                        if target is not None:
                            unique.setdefault(tuple(int(v) for v in target), target)
                    candidates = np.asarray(list(unique.values()), dtype=np.int64).reshape(-1, 2)
                # A* paths are in native grid coordinates, not LaMa's aligned frame.
                h, w = mapper.obs_map.shape
                mean_native = np.asarray(mean)[ph:ph+h, pw:pw+w]
                var_native = var[ph:ph+h, pw:pw+w]
                centers, costs, event = pathwise_scorer(
                    candidates, robot, grid, mapper.obs_map, mean_native, var_native,
                    ray_range=profile["range_m"]*PPM)
                if profile["project_goals"]:
                    event["goal_feasibility"] = projections
                append_jsonl(str(output_dir / "pipe_decisions.jsonl"), dict(event, tick=int(t)))
                if len(centers) == 0:
                    status(mission, started, t, True, "PIPE_NO_REACHABLE_FRONTIER_NOT_GT")
                    return
            else:
                centers, costs, _, _, _, _ = score_frontiers(raw, robot, mapper.obs_map, mean, var,
                                             PAD, ph, pw, ray_range=profile["range_m"]*PPM)
            log.decision(t, robot, mapper.obs_map, mean, var, centers, costs,
                         time.time()-pred_start, PAD, ph, pw, PPM)
            if policy is not None:
                goal = policy.choose(t, centers, costs, robot, grid, mapper, mean, var, reset=True)
                if goal is None:
                    status(mission, started, t, False, "NO_VALID_FRONTIER_POLICY")
                    return
            elif profile["project_goals"]:
                guard = CommonGoalFeasibility(mapper.obs_map, grid, robot, PPM,
                                             min_goal_distance_m=1, max_offset_m=1.2)
                goal, _, path, event = guard.select_ranked(centers, costs)
                append_jsonl(str(output_dir / "common_goal_feasibility.jsonl"),
                             {"tick": int(t), "method": method, "event": event})
                if goal is None:
                    status(mission, started, t, False, "COMMON_GOAL_NO_FEASIBLE_FRONTIER")
                    return
            else:
                goal = centers[np.argmin(costs)]
                while not valid_goal(goal, grid, robot):
                    centers, costs, goal = reselect(centers, costs)
                    if goal is None:
                        status(mission, started, t, False, "NO_VALID_FRONTIER_RESELECTION")
                        return
        if path is None:
            path = pyastar2d.astar_path(grid, robot, goal, allow_diagonal=False)
        if policy is None and profile["project_goals"] and path is None:
            status(mission, started, t, False, "COMMON_GOAL_POSTCHECK_MISMATCH")
            return
        while path is None:
            if policy is not None:
                policy.reject_last()
                goal = policy.choose(t, centers, costs, robot, grid, mapper, mean, var, reset=False)
            else:
                centers, costs, goal = reselect(centers, costs)
            if goal is None:
                status(mission, started, t, False, "frontier_region_centers")
                return
            path = pyastar2d.astar_path(grid, robot, goal, allow_diagonal=False)
        log.plan(t, robot, goal, path, PPM)
        next_pose = sim_utils.psuedo_traj_controller(path[:, 0], path[:, 1], plan_ind_to_use=STEP_CELLS)
        cv2.imwrite(str(global_obs / ("%08d.png" % t)), smu.convert_01_single_channel_to_0_255_3_channel(mapper.obs_map))
        np.save(str(odom), poses)
        robot = next_pose
        if mapper.gt_map[tuple(robot)] == 1:
            status(mission, started, t, False, "hit_wall")
            return
        poses = np.concatenate([poses, np.atleast_2d(robot)], axis=0)
        mapper.observe_and_accumulate_given_pose(robot)
        log.scan(t, robot, mapper.obs_map, time.time()-tick_start, PPM)
        status(mission, started, t, False, "")
    # Distinguish budget exhaustion from absence of valid frontiers.
    np.save(str(odom), poses)
    status(mission, started, t, False, "SMOKE_TEST_LIMIT" if max_steps is not None and max_steps < profile["budget"] else "TICK_BUDGET_INCOMPLETE")

def main(policy_factory=None, method_name="MapEx", pathwise_scorer=None):
    parser = argparse.ArgumentParser(description="Run %s in native 2D simulation" % method_name)
    maps_dir = Path(__file__).resolve().parents[1] / "maps"
    catalog = json.loads((maps_dir / "catalog.json").read_text())
    available = list(catalog)
    parser.add_argument("--map", type=str.upper, choices=available,
                        default="GD2",
                        help="Map name from the maps directory")
    parser.add_argument("--pose", type=str.upper, help="Starting pose ID; defaults to the map's standard pose")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--models", type=Path, default=Path("pretrained_models/weights/lama_ensemble"))
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--max-steps",type=int,help="Optional smoke-test limit; planner budget is unchanged")
    args = parser.parse_args()
    selected = catalog[args.map]
    pose = args.pose or selected["default_pose"]
    if pose not in selected["poses"]:
        parser.error("Available poses for %s: %s" % (args.map, ", ".join(selected["poses"])))
    run(maps_dir / selected["file"], selected["poses"][pose], args.output,
        args.models, selected["environment"], args.device,
        policy_factory=policy_factory, pathwise_scorer=pathwise_scorer, max_steps=args.max_steps)

if __name__ == "__main__":
    main()
