"""One read-only planning process per supervised physical episode.

The worker loads LaMa once and retains the shared SET structure state in
memory. Requests and replies are atomic JSON files. No ROS or robot I/O.
"""
import argparse
import json
import os
from pathlib import Path
import time
import traceback
from .planner import decision, supervisor_score, HORIZON


def atomic_write(path, value):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value,allow_nan=False))
    os.replace(str(tmp),str(path))


def serve(directory, planner, parent_pid, parent_alive=None):
    directory=Path(directory)
    if parent_alive is None:
        parent_alive=lambda: os.getppid()==parent_pid
    atomic_write(directory/"ready.json",{"pid":os.getpid()})
    last=0
    while parent_alive() and not (directory/"stop").exists():
        request=directory/"request.json"
        if not request.is_file():
            time.sleep(.05)
            continue
        req=json.loads(request.read_text())
        if req["id"]==last:
            time.sleep(.05)
            continue
        if req["id"]!=last+1:
            raise RuntimeError("Invalid request sequence")
        last=req["id"]
        try:
            snapshot=json.loads(Path(req["snapshot"]).read_text())
            result=decision(planner,snapshot,req["elapsed"],req["excluded"])
            score=supervisor_score(result,snapshot,req["robot"])
            if not parent_alive() or (directory/"stop").exists():
                return
            atomic_write(directory/"response.json",{"id":last,"score":score})
        except Exception:
            atomic_write(directory/"response.json",{"id":last,"error":traceback.format_exc()})
            raise


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--method",choices=("mapex","mtp","set"),required=True)
    p.add_argument("--models",type=Path,required=True)
    p.add_argument("--device",default="cpu")
    p.add_argument("--session",type=Path,required=True)
    p.add_argument("--parent-pid",type=int,required=True)
    a=p.parse_args()
    if os.getppid()!=a.parent_pid or (a.session/"stop").exists():
        raise RuntimeError("Supervisor is not active")
    from common.live_planner import Planner
    planner=Planner(a.method,a.models,a.device,horizon=HORIZON,inflation_cells=3)
    serve(a.session,planner,a.parent_pid)


if __name__=="__main__":
    main()
