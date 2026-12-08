"""JF-MXRAY visibility: MapEx probabilistic raycast, PAPER_CORRECTED variant, as gain-cell ids.

Python 3.6 compatible (no `from __future__ import annotations`, no dataclasses).

COPIED VERBATIM (body unchanged, only the module header differs) from
  newlab/independent_eval/phase3/planner/mxgeom.py  sha256 3af5ab8108501df07b72e334dbfcd6c60ba93ef879adc44d6c0a56df715d7d4a
  lines 44-241: _bresenham, _prob_hit_points, _draw_closed_bresenham, _bfs4, _EMPTY, _flood, vis_flat.
mxgeom itself re-implements independent_eval/sim/rescore.prob_vis_mask (== MapEx@53636bd
simple_mask_utils.get_free_points(use_prob=True) + get_vis_mask with the PAPER_CORRECTED patch:
the LaMa mean is accumulated along each ray, reset once per ray, the ray stops at the first cell
where the sum >= 0.8; 250 rays, 200 px = 20 m; visible set = flood fill of Polygon(hits).buffer(1)).
Equality with sim.rescore.prob_vis_mask is tested in tests/test_mxray.py.

NEW here: `MxRayVisibility`, a drop-in for topo_planner.visibility.Visibility (same `gain_ids`
/ `calls` interface) used by the R2 objective.  Frame handling:
  * input `mean` is the CORE-frame LaMa mean (aligned with obs: observed free = 0, observed
    occupied = 1, as logged by plain_mapex_logger / cropped by topo_policy.core_inputs);
  * it is re-padded with the 500-cell native pad filled with 1.0 (like sim.rescore.pad_core
    with pad_mean=1.0): rays stop at the core border, as in R2's Visibility;
  * rays start at the candidate cell itself (no -pad_h1/-pad_w1 LaMa offset; MapEx's own
    score_frontiers raycasts from a point shifted by that offset, see phase1/DATA_SIM.md §2);
  * float truncation frame = padded obs frame (poly_base=(0, 0)), i.e. exactly
    sim.rescore.prob_vis_mask(pad_core(mean, 1.0), rc + PAD).
"""

import numba as nb
import numpy as np
from shapely.geometry import MultiPolygon, Polygon

PAD = 500                 # occupied pad around the KTH core (explore.py pd_size)
PRED_RANGE = 200          # pred_vis_configs: 20 m * 10 px/m
PRED_RAYS = 250           # pred_vis_configs.num_laser
HIT_THR = 0.8             # hit_prob_threshold (PAPER_CORRECTED: accumulated per ray)
_HALF = 204               # crop half-size for a 200-px raycast

# ============================================================== BEGIN COPY mxgeom.py L44-241
# ----------------------------------------------------------------------------- raycast
@nb.njit(cache=True)
def _bresenham(x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    steep = abs(dy) > abs(dx)
    if steep:
        x1, y1 = y1, x1
        x2, y2 = y2, x2
    swapped = False
    if x1 > x2:
        x1, x2 = x2, x1
        y1, y2 = y2, y1
        swapped = True
    dx = x2 - x1
    dy = y2 - y1
    error = int(dx / 2.0)
    ystep = 1 if y1 < y2 else -1
    y = y1
    n = x2 - x1 + 1
    pts = np.empty((n, 2), np.int64)
    for i, x in enumerate(range(x1, x2 + 1)):
        if steep:
            pts[i, 0] = y; pts[i, 1] = x
        else:
            pts[i, 0] = x; pts[i, 1] = y
        error -= abs(dy)
        if error < 0:
            y += ystep
            error += dx
    if swapped:
        pts = pts[::-1].copy()
    return pts


@nb.njit(cache=True)
def _prob_hit_points(grid, r, c, laser_range, num_laser, thresh, o0, o1):
    """MapEx probabilistic raycast, PAPER_CORRECTED variant: grid values accumulated along each ray
    (reset once per ray), the ray stops at the first cell where the sum >= thresh.
    (o0,o1): offset of the absolute frame in which the ray end points r+range*cos are truncated
    (float truncation depends on the absolute coordinate value)."""
    H, W = grid.shape
    orient = np.linspace(0, 2 * np.pi, num_laser)
    hit = np.empty((num_laser, 2), np.int64)
    nh = 0
    for k in range(num_laser):
        e0 = np.int64((r + o0) + laser_range * np.cos(orient[k])) - o0
        e1 = np.int64((c + o1) + laser_range * np.sin(orient[k])) - o1
        pts = _bresenham(r, c, e0, e1)
        acc = 0.0
        for i in range(pts.shape[0]):
            x = pts[i, 0]; y = pts[i, 1]
            if x < 1 or x >= H - 1 or y < 1 or y >= W - 1:
                if i != 0:
                    hit[nh, 0] = pts[i - 1, 0]; hit[nh, 1] = pts[i - 1, 1]; nh += 1
                break
            acc += grid[x, y]
            if acc >= thresh:
                hit[nh, 0] = x; hit[nh, 1] = y; nh += 1
                break
            if i == pts.shape[0] - 1:
                hit[nh, 0] = e0; hit[nh, 1] = e1; nh += 1
                break
    return hit[:nh]


@nb.njit(cache=True)
def _draw_closed_bresenham(grid, pts, off0, off1):
    n = pts.shape[0]
    px = pts[0, 0]
    py = pts[0, 1]
    for k in range(n + 1):
        ix = pts[k % n, 0] if k < n else pts[0, 0]
        iy = pts[k % n, 1] if k < n else pts[0, 1]
        x1, y1, x2, y2 = px, py, ix, iy
        dx = x2 - x1
        dy = y2 - y1
        steep = abs(dy) > abs(dx)
        if steep:
            x1, y1 = y1, x1
            x2, y2 = y2, x2
        if x1 > x2:
            x1, x2 = x2, x1
            y1, y2 = y2, y1
        dx = x2 - x1
        dy = y2 - y1
        error = int(dx / 2.0)
        ystep = 1 if y1 < y2 else -1
        y = y1
        for x in range(x1, x2 + 1):
            if steep:
                grid[y - off0, x - off1] = 0
            else:
                grid[x - off0, y - off1] = 0
            error -= abs(dy)
            if error < 0:
                y += ystep
                error += dx
        px, py = ix, iy


@nb.njit(cache=True)
def _bfs4(g, s0, s1, base0, base1, W):
    """4-connected component of open cells (g==1) containing (s0,s1). Returns flat indices in the
    full map ((i+base0)*W + j+base1), and whether the component touches the box edge."""
    h, w = g.shape
    seen = np.zeros((h, w), np.uint8)
    stack = np.empty(h * w, np.int64)
    out = np.empty(h * w, np.int64)
    n = 0
    top = 0
    stack[top] = s0 * w + s1; top += 1
    seen[s0, s1] = 1
    touches = False
    while top > 0:
        top -= 1
        v = stack[top]
        i = v // w
        j = v - i * w
        out[n] = (i + base0) * W + (j + base1); n += 1
        if i == 0 or j == 0 or i == h - 1 or j == w - 1:
            touches = True
        if i > 0 and g[i - 1, j] == 1 and seen[i - 1, j] == 0:
            seen[i - 1, j] = 1; stack[top] = v - w; top += 1
        if i < h - 1 and g[i + 1, j] == 1 and seen[i + 1, j] == 0:
            seen[i + 1, j] = 1; stack[top] = v + w; top += 1
        if j > 0 and g[i, j - 1] == 1 and seen[i, j - 1] == 0:
            seen[i, j - 1] = 1; stack[top] = v - 1; top += 1
        if j < w - 1 and g[i, j + 1] == 1 and seen[i, j + 1] == 0:
            seen[i, j + 1] = 1; stack[top] = v + 1; top += 1
    return out[:n], touches


_EMPTY = np.empty(0, np.int64)


def _flood(bnd, seed, hit, shape, base, W, b0=(0, 0)):
    """sim.mapex_native.Lidar._flood (explore/get_vis_mask flood fill) with a numba BFS instead of
    ndi.label; same seed / re-seed / retry-on-full-box logic. Returns flat indices."""
    Hs, Ws = shape
    lo = np.maximum(bnd.min(0) - 1, 0)
    hi = np.minimum(bnd.max(0) + 2, [Hs, Ws])
    for attempt in range(2):
        if attempt == 1:
            lo = np.array([0, 0]); hi = np.array([Hs, Ws])
        g = np.ones((hi[0] - lo[0], hi[1] - lo[1]), np.uint8)
        _draw_closed_bresenham(g, bnd, int(lo[0]), int(lo[1]))
        s = (int(seed[0] - lo[0]), int(seed[1] - lo[1]))
        if not (0 <= s[0] < g.shape[0] and 0 <= s[1] < g.shape[1]) or g[s] == 0:
            ip = Polygon(hit).representative_point()          # hit in the polygon frame (+b0)
            s = (int(ip.x) - int(b0[0]) - int(lo[0]), int(ip.y) - int(b0[1]) - int(lo[1]))
            try:
                if g[s] == 0:
                    return _EMPTY          # sim raises RuntimeError -> callers treat as empty
            except IndexError:
                return _EMPTY
            s = (s[0] % g.shape[0], s[1] % g.shape[1])   # numpy negative-index semantics
        cells, touches = _bfs4(g, s[0], s[1], int(lo[0] + base[0]), int(lo[1] + base[1]), W)
        if not touches or attempt == 1:
            if len(cells) == 1:
                return _EMPTY
            return cells
    raise AssertionError


def vis_flat(grid64, center, poly_base=None, ray_range=200):
    """Predicted visibility region of a 250-ray / 200-px probabilistic raycast from `center` on
    `grid64` (float64, padded frame), polygon buffer(1) + flood fill, exactly as
    phase2/rescore/common.vis_crop (== sim.rescore.prob_vis_mask). Returns flat indices r*W+c.
    poly_base: absolute frame for the float steps (ray end points int64(r + 200 cos), shapely
    buffer -> astype(int)): truncation depends on the coordinate value in rare edge cases:
      None  -> crop frame (phase2/rescore vis_crop, RESCORE reproduction)
      (a,b) -> absolute frame = obs frame + (a,b): (0,0) = obs frame (phase-1 rescore.mapex_scores),
               (pad_h1,pad_w1) = LaMa frame used by MapEx's own score_frontiers"""
    H, W = grid64.shape
    r, c = int(center[0]), int(center[1])
    if not (0 <= r < H and 0 <= c < W):
        return _EMPTY
    lo0, lo1 = max(r - _HALF, 0), max(c - _HALF, 0)
    hi0, hi1 = min(r + _HALF + 1, H), min(c + _HALF + 1, W)
    if (lo0 > 0 and r - lo0 < 202) or (lo1 > 0 and c - lo1 < 202) or (hi0 < H and hi0 - r < 203) or (hi1 < W and hi1 - c < 203):
        lo0, lo1, hi0, hi1 = 0, 0, H, W
    sub = grid64[lo0:hi0, lo1:hi1]
    rr, cc = r - lo0, c - lo1
    if poly_base is None:
        b0 = np.zeros(2, np.int64)
    else:
        b0 = np.array([lo0 + poly_base[0], lo1 + poly_base[1]], np.int64)
    hit = _prob_hit_points(sub, rr, cc, ray_range, PRED_RAYS, HIT_THR, int(b0[0]), int(b0[1]))
    if sub[rr, cc] == 1 or len(hit) == 0 or (hit == hit[0]).all():
        return _EMPTY
    hit_p = hit + b0
    shape = Polygon(hit_p).buffer(1)
    if isinstance(shape, MultiPolygon):
        return _EMPTY
    bnd = np.array(shape.exterior.coords).astype(int) - b0
    return _flood(bnd, (rr, cc), hit_p, sub.shape, (lo0, lo1), W, b0)

# ============================================================== END COPY mxgeom.py L44-241


def pad_mean_core(mean_core, pad=PAD, value=1.0):
    """Core-frame mean -> padded float64 grid (pad filled with `value`)."""
    return np.ascontiguousarray(np.pad(np.asarray(mean_core, dtype=np.float64), pad,
                                       mode="constant", constant_values=value))


class MxRayVisibility(object):
    """JF-MXRAY: `gain_ids(rc)` = ids (gain_id map, -1 = not a gain cell) of the cells inside the
    MapEx PAPER_CORRECTED visible region from core cell rc.  Same interface as R2 Visibility."""

    def __init__(self, mean_core, gain_id, pad=PAD, ray_range=200):
        if ray_range not in (120, 200):
            raise ValueError("ray range must be 120 or 200 cells")
        self.ray_range = int(ray_range)
        self.pad = int(pad)
        self.grid = pad_mean_core(mean_core, self.pad, 1.0)
        self.gain_id = np.asarray(gain_id)
        self.H, self.W = self.gain_id.shape
        self.cache = {}
        self.calls = 0

    def visible_cells(self, rc):
        """(rows, cols) in the CORE frame of the visible region (cells outside the core dropped)."""
        r, c = int(rc[0]), int(rc[1])
        flat = vis_flat(self.grid, (r + self.pad, c + self.pad), poly_base=(0, 0), ray_range=self.ray_range)
        Wp = self.grid.shape[1]
        rr = flat // Wp - self.pad
        cc = flat % Wp - self.pad
        ok = (rr >= 0) & (rr < self.H) & (cc >= 0) & (cc < self.W)
        return rr[ok], cc[ok]

    def gain_ids(self, rc):
        key = (int(rc[0]), int(rc[1]))
        got = self.cache.get(key)
        if got is not None:
            return got
        self.calls += 1
        rr, cc = self.visible_cells(key)
        if len(rr):
            ids = self.gain_id[rr, cc]
            ids = np.unique(ids[ids >= 0]).astype(np.int32)
        else:
            ids = np.zeros(0, dtype=np.int32)
        self.cache[key] = ids
        return ids
