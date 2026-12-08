"""Gazebo worker IPC; planning is shared with TurtleBot4."""
import argparse
import json
from pathlib import Path
import time
import traceback
import numpy as np
from common.live_planner import Planner, atomic_json

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--method",required=True,choices=("mapex","mtp","set"))
    p.add_argument("--models",type=Path,required=True)
    p.add_argument("--device",default="cpu")
    p.add_argument("--session",type=Path,required=True)
    a=p.parse_args()
    planner=Planner(a.method,a.models,a.device)
    atomic_json(a.session/"ready.json",{"ready":True})
    last=-1
    while not (a.session/"stop").exists():
        req=a.session/"request.json"
        if not req.exists():
            time.sleep(.05);continue
        r=json.loads(req.read_text())
        if r["id"]==last:
            time.sleep(.05);continue
        last=r["id"]
        try:
            with np.load(str(a.session/r["file"]),allow_pickle=False) as z:
                event=planner.choose(z["obs"],z["robot"],r["tick"],r["frame"],r["excluded"])
            atomic_json(a.session/"response.json",dict(id=last,result=event))
        except Exception:
            atomic_json(a.session/"response.json",dict(id=last,error=traceback.format_exc()))
            raise


if __name__=="__main__":
    main()
