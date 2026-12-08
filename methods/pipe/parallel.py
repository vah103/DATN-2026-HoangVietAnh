"""Two persistent CPU processes for independent PIPE frontier evaluations."""
import multiprocessing as mp
from multiprocessing.connection import wait
import os
from pathlib import Path
import tempfile
import time
import traceback
import sys
import numpy as np
from .mapped_inputs import ReadOnlyNpyMaps
from .planner import evaluate_candidate, assemble_result, RAY_RANGE

WORKERS = 2
TIMEOUT_S = 300.0
_THREAD_KEYS = ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS",
                "NUMEXPR_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMBA_NUM_THREADS")


def _evaluate_batch(owner, tasks, ray_range):
    obs, mean, var = owner.arrays
    unknown = obs == 0.5
    return [(index, evaluate_candidate(center, path, obs, mean, var, unknown, ray_range))
            for index, center, path in tasks]


def _worker(conn, cpu):
    try:
        os.sched_setaffinity(0, {cpu})
        if "torch" in sys.modules or "saicinpainting" in sys.modules:
            raise RuntimeError("PIPE worker must not load prediction models")
        import cv2
        cv2.setNumThreads(1)
        conn.send(("ready", os.getpid(), time.process_time()))
        while True:
            msg = conn.recv()
            if msg is None:
                break
            job, filenames, tasks, ray_range = msg
            started = time.process_time()
            rows = []
            if tasks:
                owner = ReadOnlyNpyMaps(filenames)
                try:
                    rows = _evaluate_batch(owner, tasks, ray_range)
                finally:
                    owner.close()
            conn.send(("result", job, rows, time.process_time() - started))
    except EOFError:
        pass
    except BaseException:
        try:
            conn.send(("error", traceback.format_exc()))
        except (EOFError, OSError):
            pass
    finally:
        conn.close()


class ParallelScorer:
    """Keep two spawned scoring workers for the lifetime of one exploration run."""
    def __init__(self):
        self.processes = []
        self.connections = []
        self.cpus = []
        self.job = 0
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def _receive_all(self, operation, job=None):
        pending = list(self.connections)
        replies = []
        deadline = time.monotonic() + TIMEOUT_S
        while pending:
            remaining = deadline - time.monotonic()
            ready = wait(pending, timeout=max(0, remaining))
            if not ready:
                raise RuntimeError("PIPE worker timeout")
            for conn in ready:
                reply = conn.recv()
                if reply[0] == "error":
                    raise RuntimeError(reply[1])
                if reply[0] != operation or (job is not None and reply[1] != job):
                    raise RuntimeError("Unexpected PIPE worker response")
                replies.append(reply)
                pending.remove(conn)
        return replies

    def _start(self):
        if self.closed:
            raise RuntimeError("PIPE scorer is closed")
        if self.processes:
            if not all(p.is_alive() for p in self.processes):
                raise RuntimeError("PIPE worker exited unexpectedly")
            if any(os.sched_getaffinity(p.pid) != {cpu}
                   for p, cpu in zip(self.processes, self.cpus)):
                raise RuntimeError("PIPE worker CPU affinity changed")
            return 0.0
        if not hasattr(os, "sched_getaffinity"):
            raise RuntimeError("PIPE requires Linux CPU affinity")
        available = sorted(os.sched_getaffinity(0))
        if len(available) < WORKERS:
            raise RuntimeError("PIPE requires two available CPU cores")
        self.cpus = available[:WORKERS]
        ctx = mp.get_context("spawn")
        previous = {key: os.environ.get(key) for key in _THREAD_KEYS}
        try:
            os.environ.update({key: "1" for key in _THREAD_KEYS})
            for cpu in self.cpus:
                parent, child = ctx.Pipe()
                process = ctx.Process(target=_worker, args=(child, cpu))
                try:
                    process.start()
                except BaseException:
                    parent.close()
                    raise
                finally:
                    child.close()
                self.connections.append(parent)
                self.processes.append(process)
            replies = self._receive_all("ready")
            if {r[1] for r in replies} != {p.pid for p in self.processes}:
                raise RuntimeError("PIPE worker identity mismatch")
            return sum(r[2] for r in replies)
        finally:
            for key, value in previous.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value

    def close(self, failed=False):
        self.closed = True
        for conn in self.connections:
            if not failed:
                try:
                    conn.send(None)
                except (EOFError, OSError):
                    pass
            conn.close()
        for process in self.processes:
            if failed and process.is_alive():
                process.terminate()
            process.join(timeout=1)
            if process.is_alive():
                process.terminate()
                process.join(timeout=3)
            if process.is_alive():
                import signal
                os.kill(process.pid, signal.SIGKILL)
                process.join(timeout=3)
        self.connections.clear()
        self.processes.clear()
        self.cpus.clear()

    def __call__(self, frontiers, robot, planning_map, obs_map, mean_map, variance_map, *, ray_range=RAY_RANGE):
        import pyastar2d
        if self.closed:
            raise RuntimeError("PIPE scorer is closed")
        if int(ray_range) != ray_range or ray_range <= 0:
            raise ValueError("Invalid ray range in grid cells")
        ray_range = int(ray_range)
        decision_started = time.perf_counter()
        obs = np.asarray(obs_map)
        mean = np.asarray(mean_map)
        var = (variance_map.detach().cpu().numpy()
               if hasattr(variance_map, "detach") else np.asarray(variance_map))
        if obs.ndim != 2 or mean.shape != obs.shape or var.shape != obs.shape or planning_map.shape != obs.shape:
            raise ValueError("PIPE requires aligned 2D arrays")
        if not np.isfinite(mean).all() or not np.isfinite(var).all():
            raise ValueError("PIPE requires finite predictions")
        if not np.isin(obs, (0.0, 0.5, 1.0)).all():
            raise ValueError("Invalid occupancy values")
        wall = time.perf_counter()
        cpu = time.process_time()
        paths = [pyastar2d.astar_path(planning_map, robot, np.asarray(q),
                                     allow_diagonal=False) for q in frontiers]
        astar_wall = time.perf_counter() - wall
        astar_cpu = time.process_time() - cpu
        started = time.perf_counter()
        parent_started = time.process_time()
        tasks = [(i, [int(q[0]), int(q[1])], np.asarray(path, dtype=np.int64))
                 for i, (q, path) in enumerate(zip(frontiers, paths))
                 if path is not None and np.asarray(path).size]
        dropped = len(paths) - len(tasks)
        worker_cpu = 0.0
        rows = []
        try:
            if tasks:
                worker_cpu = self._start()
                with tempfile.TemporaryDirectory(prefix="pipe_score_") as temp:
                    files = []
                    for name, array in zip(("observed", "mean", "variance"), (obs, mean, var)):
                        path = Path(temp) / (name + ".npy")
                        np.save(str(path), array, allow_pickle=False)
                        files.append(str(path))
                    self.job += 1
                    for slot, conn in enumerate(self.connections):
                        conn.send((self.job, files, tasks[slot::WORKERS], ray_range))
                    replies = self._receive_all("result", self.job)
                worker_cpu += sum(r[3] for r in replies)
                rows = sorted([row for reply in replies for row in reply[2]],
                              key=lambda row: row[0])
                if [r[0] for r in rows] != [t[0] for t in tasks]:
                    raise RuntimeError("Missing or duplicate PIPE frontier scores")
                if any(row[1]["candidate_rc"] != task[1] for row, task in zip(rows, tasks)):
                    raise RuntimeError("PIPE frontier result mismatch")
            centers, costs, log = assemble_result(
                [row[1] for row in rows], dropped, started, worker_cpu,
                len(self.processes), min(len(tasks), WORKERS), astar_wall, astar_cpu,
                time.process_time() - parent_started)
            log["ray_range_cells"] = ray_range
            log["decision_wall_seconds"] = time.perf_counter() - decision_started
            log["decision_cpu_seconds"] = log["scoring_cpu_seconds"] + astar_cpu
            return centers, costs, log
        except BaseException:
            self.close(failed=True)
            raise
