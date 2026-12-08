"""Fail-closed episode-scoped lifecycle for the read-only planner worker."""
import atexit
import json
import os
from pathlib import Path
import subprocess
import time


class WorkerClient:
    def __init__(self, directory, argv, env, cwd, stopped):
        self.directory=Path(directory)
        self.argv=list(argv)
        self.env=env
        self.cwd=str(cwd)
        self.stopped=stopped
        self.process=None
        self.closed=False
        self.sequence=0
        atexit.register(self.close)

    def start(self):
        if self.closed:
            raise RuntimeError("Planner worker is closed")
        if self.process is not None:
            if self.process.poll() is not None:
                raise RuntimeError("Planner worker exited; refusing restart")
            return
        if self.stopped():
            raise RuntimeError("Supervisor stopped")
        self.directory.mkdir(parents=True,exist_ok=False)
        with (self.directory/"worker.log").open("w") as log:
            self.process=subprocess.Popen(self.argv+["--session",str(self.directory),
                                                     "--parent-pid",str(os.getpid())],
                                          cwd=self.cwd,env=self.env,stdin=subprocess.DEVNULL,
                                          stdout=log,stderr=subprocess.STDOUT)

    def check(self,deadline):
        if self.closed or self.stopped():
            raise RuntimeError("Supervisor stopped")
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError("Planner worker exited; see worker.log")
        if time.monotonic()>=deadline:
            raise TimeoutError("Planner decision timed out")

    def request(self,snapshot,elapsed,excluded,robot,timeout):
        try:
            deadline=time.monotonic()+timeout
            self.start()
            ready=self.directory/"ready.json"
            while not ready.is_file():
                self.check(deadline)
                time.sleep(.05)
            self.check(deadline)
            if json.loads(ready.read_text())["pid"]!=self.process.pid:
                raise RuntimeError("Planner worker identity mismatch")
            self.sequence+=1
            value=dict(id=self.sequence,snapshot=str(Path(snapshot).resolve()),
                       elapsed=float(elapsed),excluded=excluded,robot=str(robot))
            tmp=self.directory/"request.tmp"
            tmp.write_text(json.dumps(value,allow_nan=False))
            os.replace(str(tmp),str(self.directory/"request.json"))
            p=self.directory/"response.json"
            while True:
                self.check(deadline)
                if p.is_file():
                    response=json.loads(p.read_text())
                    if response["id"]==self.sequence:
                        if "error" in response:
                            raise RuntimeError(response["error"])
                        return response["score"]
                    if response["id"]>self.sequence:
                        raise RuntimeError("Unexpected planner response")
                time.sleep(.05)
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.closed:
            return
        self.closed=True
        atexit.unregister(self.close)
        if self.process is None:
            return
        (self.directory/"stop").touch()
        try:
            self.process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def __enter__(self):
        return self

    def __exit__(self,*args):
        self.close()
