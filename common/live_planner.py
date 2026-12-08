"""Shared live-grid planning for Gazebo and TurtleBot4; no ROS or motor I/O."""
import argparse
import json
import os
from pathlib import Path
import time
import traceback
import numpy as np
from scipy.ndimage import binary_dilation
import pyastar2d
from common.lama_pred_utils import load_lama_model, get_lama_transform
from common.prediction import predict_three_models_cropped, centered_padding
from common.sim_utils import FrontierPlanner
from common.goal_feasibility import CommonGoalFeasibility, append_jsonl, _jsonable
from common.native_inputs import unlock_ticks
from common.live_structure_state import align_state
from methods.mapex.planner import score_frontiers
from methods.mtp import MTPPlanner
from methods.set import SETPlanner, build_structure, generate_structure_nodes


def atomic_json(path, value):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(_jsonable(value),allow_nan=False))
    os.replace(str(tmp),str(path))


class Planner:
    def __init__(self, method, models_dir, device, horizon=500, inflation_cells=7):
        self.method=method
        if method not in ("mapex","mtp","set") or horizon<=0 or inflation_cells not in (3,7):
            raise ValueError("Invalid live planning configuration")
        self.horizon=float(horizon)
        self.inflation_cells=inflation_cells
        self.device=device
        self.models=[load_lama_model(str(models_dir/("train_%d"%i)),device=device) for i in (1,2,3)]
        self.transform=get_lama_transform("default_map_eval",(512,512))
        self.frontier=FrontierPlanner(score_mode="visvarprob")
        self.mtp=MTPPlanner(horizon,120) if method=="mtp" else None
        self.set=SETPlanner(horizon,120) if method=="set" else None
        self.state=None
        self.frame=None

    def choose(self, obs, robot, tick, frame, excluded):
        if not 0 <= float(tick) < self.horizon:
            return dict(goal_rc=None,reason="time_budget")
        obs=np.asarray(obs,dtype=np.float32)
        robot=np.asarray(robot,dtype=np.int64)
        if obs.ndim!=2 or not np.isin(obs,(0.,.5,1.)).all():
            raise ValueError("Invalid live occupancy grid")
        if not (0<=robot[0]<obs.shape[0] and 0<=robot[1]<obs.shape[1]):
            raise ValueError("Robot outside live grid")
        if frame!=self.frame:
            self.state=align_state(self.state,self.frame,frame)
            self.frame=list(frame)
        finite=(obs==0)&~binary_dilation(obs==1,structure=np.ones((self.inflation_cells,self.inflation_cells),bool))
        finite[tuple(robot)]=True
        grid=np.where(finite,1.,np.inf).astype(np.float32)
        raw,_,_=self.frontier.get_frontier_centers_given_obs_map(obs)
        if not len(raw):
            return dict(goal_rc=None,reason="no_frontier")
        ph,pw=centered_padding(obs.shape[0]),centered_padding(obs.shape[1])
        padded=np.pad(obs,(ph,pw),mode="constant",constant_values=0)
        started=time.perf_counter()
        _,mean,var,_=predict_three_models_cropped(obs,self.models,self.transform,padded,device=self.device,native_pad=0)
        mean=np.asarray(mean[ph[0]:ph[0]+obs.shape[0],pw[0]:pw[0]+obs.shape[1]],dtype=np.float32)
        var=np.asarray(var[ph[0]:ph[0]+obs.shape[0],pw[0]:pw[0]+obs.shape[1]],dtype=np.float32)
        forecast=time.perf_counter()-started
        started=time.perf_counter()
        pts,costs,_,_,_,_=score_frontiers(raw,robot,obs,mean,var,0,0,0,ray_range=120)
        guard=CommonGoalFeasibility(obs,grid,robot,10,min_goal_distance_m=1.0,max_offset_m=1.2)
        projections={}
        paths={}
        diagnostics=[]
        excluded=set(tuple(q) for q in excluded)
        def project(raw):
            raw=tuple(int(v) for v in raw)
            if raw not in projections:
                q,path,diag=guard.resolve(raw)
                goal=None if q is None else tuple(int(v) for v in q)
                projections[raw]=goal
                if goal is not None:paths[goal]=path
                diagnostics.append(diag)
            return projections[raw]
        def feas(q):
            path=paths.get(tuple(q))
            return unlock_ticks(path,q,10) if path is not None else None
        for p in pts:project(p)
        result=None
        if self.mtp is not None:
            result=self.mtp.plan(obs,mean,robot,finite,pts,tick,projections=projections,feas_unlock=feas,exclude_goals=excluded)
        if self.set is not None:
            structure=build_structure(obs,mean,var,robot,10,self.state)
            self.state=structure.state
            result=self.set.plan(obs,mean,robot,structure,finite,pts,tick,
                                 structure_proposals=generate_structure_nodes(structure),
                                 project=project,feas_unlock=feas,exclude_goals=excluded)
        goal=None;kind=None
        if result is not None:
            for q,k in result["goals"]:
                q=tuple(int(v) for v in q)
                if q not in excluded and paths.get(q) is not None:
                    goal=q;kind=k;break
        if goal is None:
            for i in np.argsort(costs,kind="mergesort"):
                q=project(pts[i])
                if q is not None and q not in excluded:
                    goal=q;kind="mapex_frontier";break
        return dict(goal_rc=goal,goal_kind=kind,robot_rc=robot,tick=tick,
                    forecast_s=forecast,selection_s=time.perf_counter()-started,
                    candidate_count=len(pts),goal_feasibility=diagnostics,
                    planner=None if result is None else result["log"])
