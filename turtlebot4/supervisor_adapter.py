"""Integration hook for the existing physical TurtleBot4 safety supervisor.

Import the factory inside an already provisioned supervisor. The original
launcher, motion lease, hardware gate, battery watchdog, verified map cache,
Nav2 navigator and shutdown/recording processes remain external requirements.
This module does not arm, launch or directly command a robot.
"""
import json
import os
from pathlib import Path
import sys
import time
from .worker_client import WorkerClient


ROOT=Path(__file__).resolve().parents[1]


def make_driver(runtime_dir, method, robot, out, armed, planner_python, models, lama_root,
                extra_pythonpath="", device="cpu"):
    """Replace decision scoring and route preview only, never motion handling.

    Call this from the installed supervisor's session factory. The supervisor
    must still enforce its original arm context, stop files and 900 s watchdog.
    """
    runtime=Path(runtime_dir).resolve(strict=True)
    if method not in ("mapex","mtp","set"):
        raise ValueError("Unsupported method")
    if not (runtime/"run_context.py").is_file():
        raise ValueError("Missing original verified runtime")
    session_dir=runtime/"p23_transient_recovery"
    if not (session_dir/"session.py").is_file():
        raise ValueError("Missing physical safety session")
    sys.path.insert(0,str(runtime))
    sys.path.insert(0,str(session_dir))
    from session import ContinuousDriver
    from run_context import verify_execution, bind_score_context
    out=Path(out).resolve()
    if armed:
        verify_execution(str(robot),out)
    epoch=time.monotonic()
    interpreter=Path(planner_python).expanduser().absolute()
    model_dir=Path(models).expanduser().resolve(strict=True)
    lama=Path(lama_root).expanduser().resolve(strict=True)
    if not interpreter.is_file() or not (lama/"saicinpainting").is_dir():
        raise ValueError("Invalid planner environment")

    class SharedDriver(ContinuousDriver):
        def __init__(self,*args):
            super().__init__(*args)
            env=self.score_env.copy()
            env["PYTHONPATH"]=os.pathsep.join([str(ROOT),str(lama)]+([extra_pythonpath] if extra_pythonpath else []))
            env["PYTHONNOUSERSITE"]="1"
            self.worker=WorkerClient(out/"planner_session",
                [str(interpreter),"-B","-m","turtlebot4.planner_worker",
                 "--method",method,"--models",str(model_dir),"--device",device],
                env,ROOT,self.stopped)

        def close(self):
            self.worker.close()

        def __enter__(self):
            return self

        def __exit__(self,*args):
            self.close()

        def native_score(self,snapshot,lock,cache):
            if self.stopped():
                self.close()
                raise RuntimeError("Supervisor stopped")
            elapsed=time.monotonic()-epoch
            remaining=900.-elapsed
            if remaining<=0:
                self.close()
                raise RuntimeError("Mission budget exhausted")
            p=self.directory
            excluded=[]
            reached=out.parent/"reached.json"
            if reached.is_file():
                excluded=json.loads(reached.read_text())
            score=self.worker.request(p/"snapshot.json",elapsed,excluded,robot,
                                      timeout=min(180.,remaining))
            score=bind_score_context(score,snapshot)
            # Do not misclassify lack of an executable target as successful completion.
            if score["selected_goal"] is None and score["planner_result"].get("reason")!="no_frontier":
                self.close()
                raise RuntimeError("No feasible shared-planner goal")
            (p/"score.json").write_text(json.dumps(score,indent=2,allow_nan=False))
            return score

        def plan(self,snapshot,score,blocked,opts):
            # Do not enable an alternate legacy planner or bootstrap in this adapter.
            # The original preview still verifies publisher, timestamp, TF, route,
            # clearance, blocked goals and Nav2 response before inherited follow().
            if opts is not None or getattr(self,"force_bootstrap",False):
                raise RuntimeError("Shared planner requires a safely observable initial map")
            p=self.directory
            (p/"blocked.json").write_text(json.dumps(blocked))
            (p/"visited.json").write_text("[]")
            cmd=[sys.executable,"-u",str(ROOT/"turtlebot4/plan_preview.py"),
                 "--score",str(p/"score.json"),"--out",str(p/"plan.json"),
                 "--blocked",str(p/"blocked.json"),"--visited",str(p/"visited.json")]
            env=self.env.copy()
            env["PYTHONPATH"]=os.pathsep.join([str(runtime),env.get("PYTHONPATH","")])
            self.child(cmd,p/"plan.log",env,180)
            return json.loads((p/"plan.json").read_text())

    return SharedDriver(str(robot),out,armed)
