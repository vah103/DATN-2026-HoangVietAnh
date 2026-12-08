"""PIPE pathwise information gain for native 2D indoor exploration."""
import time
import numpy as np
from shapely.geometry import Polygon, MultiPolygon, GeometryCollection
from shapely.ops import unary_union
from common.probabilistic_rays import get_free_points


PATH_SAMPLE_INTERVAL = 3
RAY_RANGE = 200
RAY_COUNT = 250
HIT_THRESHOLD = 0.8


def _geometry_from_endpoints(endpoints):
    polygons = []
    for endpoint_set in endpoints:
        arr = np.asarray(endpoint_set)
        if arr.ndim == 2 and arr.shape[0] >= 3 and arr.shape[1] == 2:
            # PIPE uses (row, col) directly as Shapely coordinates; retain that
            # convention rather than silently transposing a pinned method.
            poly = Polygon(arr).buffer(1)
            if not poly.is_empty:
                polygons.append(poly)
    return unary_union(polygons) if polygons else GeometryCollection()

def _mask_from_geometry(geometry, shape) -> np.ndarray:
    """Rasterize union geometry to a unique-cell mask, preserving holes.

    Shapely coordinates intentionally remain (row, col), matching the upstream
    helper. Coordinates are rounded with np.rint and rasterized with OpenCV
    fillPoly; interior rings, including their rasterized borders, are cleared.
    This differs from upstream flood fill and is not a Shapely center test.
    """
    if geometry.is_empty:
        return np.zeros(shape, dtype=bool)
    # Fast native-scale rasterization: PIPE's merged visibility geometry is
    # already the union of all sampled point polygons; each cell counted once.
    # The upstream Polygon input uses (row,col) as (x,y); OpenCV expects
    # (col,row), hence we reverse each coordinate pair for fillPoly.
    import cv2
    mask = np.zeros(shape, dtype=np.uint8)
    if isinstance(geometry, Polygon):
        components = [geometry]
    elif isinstance(geometry, MultiPolygon):
        components = list(geometry.geoms)
    elif isinstance(geometry, GeometryCollection):
        components = [g for g in geometry.geoms if isinstance(g, Polygon)]
    else:
        raise ValueError("unsupported merged visibility geometry: "+geometry.geom_type)
    for poly in components:
        if poly.is_empty:
            continue
        boundary = np.rint(np.asarray(poly.exterior.coords)[:, ::-1]).astype(np.int32)
        cv2.fillPoly(mask, [boundary], color=1)
        for inner in poly.interiors:
            hole = np.rint(np.asarray(inner.coords)[:, ::-1]).astype(np.int32)
            cv2.fillPoly(mask, [hole], color=0)
    return mask.astype(bool)

def _hit_points(mean_map, point, ray_range):
    rc = (int(point[0]), int(point[1]))
    if mean_map[rc] == 1:
        return np.empty((0, 2), dtype=np.int64)
    _, hits, _ = get_free_points(mean_map, rc, ray_range, RAY_COUNT,
                                 use_prob=True, hit_prob_thresh=HIT_THRESHOLD)
    if len(hits) == 0 or np.all(hits == hits[0]):
        return np.empty((0, 2), dtype=np.int64)
    return np.asarray(hits, dtype=np.int64)


def evaluate_candidate(center, path, obs_map, mean_map, variance_map, unknown, ray_range=RAY_RANGE):
    """Score one reachable frontier path."""
    full = np.asarray(path, dtype=np.int64)
    sampled = full[PATH_SAMPLE_INTERVAL - 1::PATH_SAMPLE_INTERVAL]
    if len(sampled) == 0:
        visible = np.zeros(obs_map.shape, dtype=bool)
        status = "empty_sample"
    else:
        endpoints = [_hit_points(mean_map, q, ray_range) for q in sampled]
        visible = _mask_from_geometry(_geometry_from_endpoints(endpoints), obs_map.shape)
        status = "ok" if visible.any() else "empty_visibility"
    visible_unknown = visible & unknown
    with np.errstate(over="ignore", invalid="ignore"):
        gain = float(variance_map[visible_unknown].sum())
    score = gain / max(1, len(sampled))
    if not np.isfinite(score):
        score, status = float("-inf"), "nonfinite_score"
    return dict(candidate_rc=[int(center[0]), int(center[1])],
                        score=score, cost=-score if np.isfinite(score) else float("inf"),
                        gain=gain, full_path_steps=len(full), sampled_path_steps=len(sampled),
                        visible_unknown_cells=int(visible_unknown.sum()), status=status)


def assemble_result(details, dropped, started, worker_cpu, worker_count, active_workers, astar_wall, astar_cpu, parent_cpu):
    fallback = None
    if not details:
        fallback = "NO_REACHABLE_FRONTIER"
    elif not any(np.isfinite(d["cost"]) for d in details):
        for d in details:
            d.update(score=0.0, cost=0.0, gain=0.0, status="ALL_NONFINITE_FALLBACK")
        fallback = "ALL_NONFINITE_SCORES"
    elif any(not np.isfinite(d["cost"]) for d in details):
        details = [d for d in details if np.isfinite(d["cost"])]
        fallback = "NONFINITE_CANDIDATES_DROPPED"
    centers = np.asarray([d["candidate_rc"] for d in details], dtype=np.int64).reshape(-1, 2)
    costs = np.asarray([d["cost"] for d in details], dtype=np.float64)
    log = dict(method="PIPE", candidates=details, dropped_unreachable=dropped,
               fallback_reason=fallback, scoring_wall_seconds=time.perf_counter()-started,
               scoring_cpu_seconds=parent_cpu+worker_cpu, worker_cpu_seconds=worker_cpu,
               astar_wall_seconds=astar_wall, astar_cpu_seconds=astar_cpu,
               parallel_workers=worker_count, active_workers=active_workers)
    return centers, costs, log
