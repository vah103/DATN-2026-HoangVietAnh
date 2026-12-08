"""Read-only decision adapter for saved or verified live TurtleBot4 snapshots.

Outputs a proposal, never an action goal, velocity command or motion lease.
"""
import argparse
import json
import math
from pathlib import Path
import time
from .snapshot import prepare, rc_to_xy, xy_to_rc

DURATION_S=900.
TICK_RATE=.26/.30
HORIZON=int(DURATION_S*TICK_RATE)


def decision(planner,snapshot,elapsed_s,excluded_xy=()):
    if not math.isfinite(elapsed_s) or not 0<=elapsed_s<=DURATION_S:
        raise ValueError("Invalid elapsed mission time")
    obs,rc,frame,world=prepare(snapshot)
    tick=min(float(HORIZON),elapsed_s*TICK_RATE)
    exclude=[xy_to_rc(frame,*q) for q in excluded_xy]
    started=time.perf_counter()
    result=planner.choose(obs,rc,tick,frame,exclude)
    goal=result.get("goal_rc")
    xy=None if goal is None else rc_to_xy(frame,goal)
    return dict(result,method=planner.method,elapsed_s=elapsed_s,
                planning_resolution_m=.10,robot_xy=world,goal_xy=xy,
                decision_seconds=time.perf_counter()-started,
                motion_enabled=False)


def supervisor_score(result,snapshot,robot):
    """Build a proposal for the existing supervised route-preview interface."""
    from common.goal_feasibility import _jsonable
    rows=[]
    xy=result.get("goal_xy")
    if xy is not None:
        # This is one ranked proposal, not a fabricated information gain.
        rc=result["goal_rc"]
        rows=[dict(candidate_id=0,row=int(rc[0]),col=int(rc[1]),
                   x=float(xy[0]),y=float(xy[1]),native_valid=True,
                   score=1.,score_semantics="selected_proposal_priority",
                   goal_kind=result.get("goal_kind"))]
    return _jsonable(dict(robot=str(robot),method=result["method"],
                 motion_enabled=False,prediction_source="shared_exploration",
                 lock_event="new_selection",live_pose_xy_m=result["robot_xy"],
                 snapshot_unix_s=snapshot["captured_unix_s"],
                 run_id=snapshot["run_id"],map_stamp_ns=snapshot["map_stamp_ns"],
                 map_publisher_gid=snapshot["map_publisher_gid"],
                 candidate_scores=rows,selected_goal=rows[0] if rows else None,
                 planner_result=result))


def main():
    from common.live_planner import Planner, _jsonable
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--method",required=True,choices=("mapex","mtp","set"))
    p.add_argument("--snapshot",type=Path,required=True)
    p.add_argument("--models",type=Path,required=True)
    p.add_argument("--device",default="cpu")
    p.add_argument("--elapsed",type=float,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--supervisor-format",action="store_true")
    p.add_argument("--robot")
    p.add_argument("--excluded",type=Path)
    a=p.parse_args()
    if a.output.exists():p.error("Output already exists")
    if a.supervisor_format and not a.robot:p.error("--robot is required for supervisor format")
    s=json.loads(a.snapshot.read_text())
    excluded=json.loads(a.excluded.read_text()) if a.excluded else []
    planner=Planner(a.method,a.models,a.device,horizon=HORIZON,inflation_cells=3)
    result=decision(planner,s,a.elapsed,excluded)
    if a.supervisor_format:result=supervisor_score(result,s,a.robot)
    with a.output.open("x") as f:json.dump(_jsonable(result),f,indent=2,allow_nan=False)


if __name__=="__main__":
    main()
